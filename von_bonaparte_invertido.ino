/*
  VON BONAPARTE - robo de sumo autonomo (Arduino Uno)
  Prioridade:  1) BORDA   2) MANOBRA / ATAQUE   3) BUSCA
  Sem delay() longo: tudo por millis().  Monitor serial: 115200.

  VERSAO INVERTIDA: piso = PRETO (ou escuro), borda = BRANCO.
  Procure por ">>> MUDANCA" para achar tudo que foi alterado (sao 4 pontos).
*/
#include <Arduino.h>

// #####################################################################
// ##  MENU: AJUSTE AQUI ANTES DE ENVIAR                              ##
// #####################################################################

#define MODO 0         // 0 = COMBATE | 1 = ver sensores | 2 = testar motores
#define ESTRATEGIA 1   // 1 = ATAQUE DIRETO | 2 = ESQUIVA | 3 = FINTA NA LARGADA
#define DEBUG 1        // 1 = mensagens no monitor | 0 = competicao

// Jumper falhou? Coloque false no sensor com defeito (veja US1/US2 no monitor)
const bool US1_FUNCIONA = true;    // TRIG 2 / ECHO 4
const bool US2_FUNCIONA = true;    // TRIG 7 / ECHO 8

const int LADO_MANOBRA = 1;        // estrategias 2 e 3: 1 = direita, -1 = esquerda

// =====================================================================
// >>> MUDANCA 5: LARGADA DE LADO (robo comeca perpendicular a linha)
// =====================================================================
// Na largada o oponente esta na LATERAL. Depois dos 5 s o robo gira parado
// para esse lado, procurando, ANTES de sair andando para a frente.
const int LADO_INICIAL = 1;        // 1 = oponente a DIREITA | -1 = a ESQUERDA

// ---------------- VELOCIDADES (PWM 0 a 255) ----------------
const int VEL_ATAQUE      = 255;   // use ~160 enquanto testa
const int VEL_BUSCA       = 130;   // avanco procurando
const int VEL_GIRO        = 160;   // giro procurando
const int VEL_RE          = 220;   // re ao ver a linha (precisa frear o ataque)
const int VEL_GIRO_FUGA   = 180;   // giro depois da re
const int VEL_AVANCO_FUGA = 200;   // sensor traseiro viu a linha
const int VEL_MANOBRA     = 200;   // esquiva e finta
const int VEL_ARCO_LENTO  = 90;    // roda de dentro do arco

// ---------------- TEMPOS (ms) ----------------
const unsigned long ESPERA_INICIAL = 5000;  // regra: 5 s parado
// fuga da linha
const unsigned long T_RE       = 300;   // re obrigatoria
const unsigned long T_RE_MAX   = 600;   // limite da re (protege de sensor travado)
const unsigned long T_GIRO     = 320;   // viu so de um lado
const unsigned long T_GIRO_180 = 480;   // viu de frente
const unsigned long T_AVANCO   = 220;   // fuga pelos traseiros
const unsigned long T_SEM_ATAQUE = 700; // apos a linha, ignora o oponente
// busca
const unsigned long T_BUSCA_FRENTE = 250;
const unsigned long T_BUSCA_GIRO   = 90;
const unsigned long T_BUSCA_PAUSA  = 70;
const unsigned long T_VARREDURA_INICIAL = 2000;  // tempo girando parado na largada
// estrategia 2: ESQUIVA (girar, contornar, voltar de frente)
const unsigned long T_ESQ_GIRO  = 180;
const unsigned long T_ESQ_ARCO  = 350;
const unsigned long T_ESQ_VOLTA = 260;
const unsigned long T_ENTRE_ESQUIVAS = 3000;
// estrategia 3: FINTA
const unsigned long T_FINTA_GIRO  = 150;
const unsigned long T_FINTA_ARCO  = 450;
const unsigned long T_FINTA_VOLTA = 280;

// ---------------- ULTRASSONICOS ----------------
const float DIST_MIN     = 2.0;
const float DIST_MAX     = 30.0;   // alcance de ataque (cm)
const float DIST_ESQUIVA = 12.0;   // estrategia 2: oponente "muito perto"
const float DIST_COLADO  = 10.0;   // abaixo disso o eco pode sumir
const float DIF_ALINHAR  = 4.0;    // diferenca que pede correcao
const unsigned long INTERVALO_PING = 30;

// =====================================================================
// >>> MUDANCA 1 de 4: BLOCO DO INFRAVERMELHO (inverteu a logica)
// =====================================================================
// AGORA: PISO = PRETO/ESCURO (leitura ALTA)  |  BORDA = BRANCO (leitura BAIXA)
// Regra: leu <= limite  =>  LINHA (branco)
//
// Os valores abaixo (118, 111...) ficam entre o branco (~90) e o preto,
// entao continuam servindo, DESDE QUE o piso escuro leia bem acima deles.
// Confirme no MODO 1: piso escuro precisa ler bem MAIOR que o limite.
//                       FC   FE   FD   TE   TD
int limiteIR[5]       = {118, 111, 113, 120, 116};   // leu <= limite = LINHA
// Calibracao sozinha nos 5 s iniciais: limite = leitura do PISO ESCURO - MARGEM.
// LIGUE COM OS 5 SENSORES SOBRE O PISO ESCURO. false = usa os valores fixos acima.
const bool AUTO_CALIBRAR = true;
const int  MARGEM_LINHA  = 25;    // distancia abaixo do piso. Ajuste pela diferenca
                                  // piso x branco (ideal: ~metade dela)
const int  PISO_MINIMO   = 40;    // aceita so piso que leia pelo menos isso
const int  HISTERESE = 4;

// ---------------- MONTAGEM ----------------
const bool MOTOR1_E_ESQUERDO = true;   // confirme no MODO 2
const bool INVERTER_M1 = false;
const bool INVERTER_M2 = true;
const bool US1_E_ESQUERDO = true;      // confirme no MODO 1

// #####################################################################
// ##  DAQUI PARA BAIXO NAO PRECISA MEXER                             ##
// #####################################################################
const byte PINO_IR[5] = {A0, A1, A2, A3, A4};
const byte TRIG[2] = {2, 7};
const byte ECHO[2] = {4, 8};
const byte M1_L_EN = 10, M1_R_EN = 11, M1_LPWM = 3, M1_RPWM = 5;
const byte M2_L_EN = 12, M2_R_EN = 13, M2_LPWM = 6, M2_RPWM = 9;

// um bit por sensor IR
const byte FC = 1, FE = 2, FD = 4, TE = 8, TD = 16;
const byte DIANTEIROS = FC | FE | FD, TRASEIROS = TE | TD, TODOS = 31;

// tipos antes de qualquer funcao (a Arduino IDE exige)
enum Estado { ESPERANDO, BUSCANDO, ATACANDO, ALINHANDO, PERDIDO, MANOBRA, FUGINDO };
struct Passo { int esq, dir; unsigned long ms; };

// ===================== MOTORES =====================
void motor(byte rpwm, byte lpwm, int vel, bool inverter) {
  if (inverter) vel = -vel;
  vel = constrain(vel, -255, 255);
  if (vel >= 0) { analogWrite(lpwm, 0); analogWrite(rpwm, vel); }
  else          { analogWrite(rpwm, 0); analogWrite(lpwm, -vel); }
}
void mover(int esq, int dir) {
  motor(M1_RPWM, M1_LPWM, MOTOR1_E_ESQUERDO ? esq : dir, INVERTER_M1);
  motor(M2_RPWM, M2_LPWM, MOTOR1_E_ESQUERDO ? dir : esq, INVERTER_M2);
}
void frente(int v)         { mover(v, v); }
void girar(int lado, int v){ mover(lado * v, -lado * v); }   // 1 = direita
void parar()               { mover(0, 0); }

// ===================== INFRAVERMELHO =====================
int  valorIR[5];
bool naLinha[5];
byte confirmaIR[5];

int lerMediana(byte pino) {
  analogRead(pino);                       // descarta apos trocar de canal
  int a = analogRead(pino), b = analogRead(pino), c = analogRead(pino);
  return max(min(a, b), min(max(a, b), c));
}

// =====================================================================
// >>> MUDANCA 2 de 4: lerSensoresIR (comparacao invertida)
// =====================================================================
byte lerSensoresIR() {                    // devolve a mascara dos que veem a linha
  byte m = 0;
  for (byte i = 0; i < 5; i++) {
    valorIR[i] = lerMediana(PINO_IR[i]);
    int lim = limiteIR[i] + (naLinha[i] ? HISTERESE : 0);   // histerese p/ cima
    if (valorIR[i] > lim)       confirmaIR[i] = 0;          // escuro = piso, sem linha
    else if (confirmaIR[i] < 2) confirmaIR[i]++;            // leu <= limite = branco
    naLinha[i] = confirmaIR[i] >= 2;      // 2 leituras seguidas
    if (naLinha[i]) m |= (1 << i);
  }
  return m;
}

// =====================================================================
// >>> MUDANCA 3 de 4: calibracao (agora mede o PISO ESCURO)
// =====================================================================
long somaPiso[5];
unsigned int amostrasPiso = 0;

void acumularPiso() {
  for (byte i = 0; i < 5; i++) somaPiso[i] += valorIR[i];
  amostrasPiso++;
}

void aplicarCalibracao() {
  if (!amostrasPiso) return;
  for (byte i = 0; i < 5; i++) {
    int piso = somaPiso[i] / amostrasPiso;
    if (piso >= PISO_MINIMO) limiteIR[i] = piso - MARGEM_LINHA;
    naLinha[i] = false;
    confirmaIR[i] = 0;
  }
#if DEBUG
  Serial.print(F("LIMITES: "));
  for (byte i = 0; i < 5; i++) { Serial.print(limiteIR[i]); Serial.print(' '); }
  Serial.println();
#endif
}

// ===================== ULTRASSONICOS =====================
volatile unsigned long ecoInicio[2], ecoDuracao[2];
volatile bool ecoPronto[2];

void tratarEco(byte i) {
  if (digitalRead(ECHO[i])) ecoInicio[i] = micros();
  else if (ecoInicio[i]) {
    ecoDuracao[i] = micros() - ecoInicio[i];
    ecoInicio[i] = 0;
    ecoPronto[i] = true;
  }
}
ISR(PCINT2_vect) { tratarEco(0); }   // pino 4
ISR(PCINT0_vect) { tratarEco(1); }   // pino 8

float distancia[2] = {-1, -1};       // so alvos dentro do alcance
float leituraReal[2] = {-1, -1};     // para o monitor
byte  falhas[2];

void registrar(byte i, float d) {
  leituraReal[i] = d;
  if (d >= DIST_MIN && d <= DIST_MAX) { distancia[i] = d; falhas[i] = 0; }
  else if (++falhas[i] >= 3)          { distancia[i] = -1; falhas[i] = 3; }
}

void lerUltrassonicos() {
  static unsigned long ultimoPing = 0;
  static byte s = 0;
  static bool disparado = false;
  if (millis() - ultimoPing < INTERVALO_PING) return;

  if (disparado) {                       // fecha a medicao anterior
    noInterrupts();
    bool ok = ecoPronto[s];
    unsigned long dur = ecoDuracao[s];
    interrupts();
    registrar(s, ok ? dur / 58.0 : -1);  // sem eco = nada, nunca "perto"
  }
  s ^= 1;
  ultimoPing = millis();
  disparado = false;
  if (digitalRead(ECHO[s])) { registrar(s, -1); return; }

  noInterrupts();
  ecoPronto[s] = false;
  ecoInicio[s] = 0;
  interrupts();
  digitalWrite(TRIG[s], LOW);  delayMicroseconds(2);
  digitalWrite(TRIG[s], HIGH); delayMicroseconds(10);
  digitalWrite(TRIG[s], LOW);
  disparado = true;
}

// distancia do alvo em cada lado, ignorando sensor desligado no menu
float distLado(bool esquerdo) {
  byte i = (esquerdo == US1_E_ESQUERDO) ? 0 : 1;
  bool funciona = (i == 0) ? US1_FUNCIONA : US2_FUNCIONA;
  return funciona ? distancia[i] : -1;
}

// ===================== ESTADOS =====================
const char* const NOME[] = {"ESPERANDO", "BUSCANDO", "ATACANDO", "ALINHANDO",
                            "PERDIDO", "MANOBRA", "FUGINDO"};
Estado estado = ESPERANDO;
unsigned long inicioEstado = 0;
int   ultimoLado = 1;                    // onde o oponente foi visto
float ultimaDist = 100;
bool  varreduraInicial = false;          // MUDANCA 5: giro de largada
unsigned long inicioVarredura = 0;

void mudarEstado(Estado novo) {
  if (novo == estado) return;
  estado = novo;
  inicioEstado = millis();
#if DEBUG
  Serial.print(F(">> ")); Serial.println(NOME[novo]);
#endif
}

// ---------------- FUGA DA LINHA ----------------
Passo fuga[2];
byte nFuga = 0, passoFuga = 0;
unsigned long inicioPasso = 0;
bool fugaDaFrente = false;
byte linhaAnterior = 0;
bool semAtaque = false;
unsigned long inicioSemAtaque = 0;

void planejarFuga(byte m) {
  passoFuga = 0; nFuga = 1; inicioPasso = millis();
  fugaDaFrente = false;
  linhaAnterior = m;

  if (m == TODOS) {                          // erguido ou calibracao ruim
    fuga[0] = {0, 0, 100};
  } else if (m & DIANTEIROS) {               // QUALQUER sensor da frente: RE
    fugaDaFrente = true;
    nFuga = 2;
    fuga[0] = {-VEL_RE, -VEL_RE, T_RE};
    int lado = ultimoLado;
    unsigned long t = T_GIRO_180;
    if ((m & FE) && !(m & FD)) { lado = 1;  t = T_GIRO; }
    if ((m & FD) && !(m & FE)) { lado = -1; t = T_GIRO; }
    fuga[1] = {lado * VEL_GIRO_FUGA, -lado * VEL_GIRO_FUGA, t};
  } else {                                   // so os traseiros: avanca
    const int V = VEL_AVANCO_FUGA;
    if ((m & TE) && (m & TD)) fuga[0] = {V, V, T_AVANCO};
    else if (m & TE)          fuga[0] = {V, V / 2, T_AVANCO};
    else                      fuga[0] = {V / 2, V, T_AVANCO};
  }
#if DEBUG
  Serial.print(F("LINHA (TD TE FD FE FC) = ")); Serial.println(m, BIN);
#endif
}

bool executarFuga(byte m) {                  // true = terminou em area segura
  unsigned long agora = millis();
  bool dandoRe = fugaDaFrente && passoFuga == 0;

  // Frente viu a linha DE NOVO enquanto avancava ou girava: volta para a re.
  // Os traseiros NUNCA cancelam a re obrigatoria.
  bool novaNaFrente = (m & DIANTEIROS) && !(linhaAnterior & DIANTEIROS);
  linhaAnterior = m;
  if (novaNaFrente && !dandoRe) planejarFuga(m);

  if (agora - inicioPasso >= fuga[passoFuga].ms) {
    bool estendeRe = fugaDaFrente && passoFuga == 0 && (m & DIANTEIROS) &&
                     !(m & TRASEIROS) && agora - inicioPasso < T_RE_MAX;
    if (!estendeRe) {
      if (passoFuga + 1 < nFuga) { passoFuga++; inicioPasso = agora; }
      else if (!m) return true;
      else planejarFuga(m);
    }
  }
  mover(fuga[passoFuga].esq, fuga[passoFuga].dir);
  return false;
}

// ---------------- ESQUIVA E FINTA ----------------
Passo roteiro[3];
byte passoManobra = 0;
unsigned long inicioManobra = 0;

// gira para um lado, contorna em arco e vira de volta para o centro
void iniciarContorno(unsigned long tGiro, unsigned long tArco, unsigned long tVolta) {
  const int L = LADO_MANOBRA, V = VEL_MANOBRA, B = VEL_ARCO_LENTO;
  roteiro[0] = {L * V, -L * V, tGiro};
  roteiro[1] = {L > 0 ? B : V, L > 0 ? V : B, tArco};
  roteiro[2] = {-L * V, L * V, tVolta};
  passoManobra = 0;
  inicioManobra = millis();
  ultimoLado = -L;                     // o oponente deve ficar deste lado
  mudarEstado(MANOBRA);
}

bool executarManobra() {               // true = terminou
  if (millis() - inicioManobra >= roteiro[passoManobra].ms) {
    if (++passoManobra >= 3) return true;
    inicioManobra = millis();
  }
  mover(roteiro[passoManobra].esq, roteiro[passoManobra].dir);
  return false;
}

// ---------------- ATAQUE ----------------
void atacar(float e, float d) {
  bool veE = e > 0, veD = d > 0;
  bool doisSensores = US1_FUNCIONA && US2_FUNCIONA;
  ultimaDist = (veE && veD) ? min(e, d) : (veE ? e : d);

  if (veE && veD) {
    mudarEstado(ATACANDO);
    if (e + DIF_ALINHAR < d)      { ultimoLado = -1; mover(VEL_ATAQUE * 2 / 3, VEL_ATAQUE); }
    else if (d + DIF_ALINHAR < e) { ultimoLado = 1;  mover(VEL_ATAQUE, VEL_ATAQUE * 2 / 3); }
    else                          frente(VEL_ATAQUE);
  } else {
    ultimoLado = veE ? -1 : 1;
    if (!doisSensores) { mudarEstado(ATACANDO); frente(VEL_ATAQUE); return; }
    mudarEstado(ALINHANDO);                    // curva para o lado que ve
    if (veE) mover(VEL_ATAQUE / 2, VEL_ATAQUE);
    else     mover(VEL_ATAQUE, VEL_ATAQUE / 2);
  }
}

// ---------------- BUSCA ----------------
void buscar() {
  // MUDANCA 5: na largada, gira parado (com pausas p/ medir) antes de avancar
  if (varreduraInicial) {
    unsigned long tv = millis() - inicioVarredura;
    if (tv < T_VARREDURA_INICIAL) {
      if (tv % (T_BUSCA_GIRO + T_BUSCA_PAUSA) < T_BUSCA_GIRO) girar(ultimoLado, VEL_GIRO);
      else                                                    parar();
      return;
    }
    varreduraInicial = false;
  }
  const unsigned long P = T_BUSCA_GIRO + T_BUSCA_PAUSA;
  unsigned long t = (millis() - inicioEstado) % (T_BUSCA_FRENTE + 8 * P);
  if (t < T_BUSCA_FRENTE)                          frente(VEL_BUSCA);
  else if ((t - T_BUSCA_FRENTE) % P < T_BUSCA_GIRO) girar(ultimoLado, VEL_GIRO);
  else                                             parar();   // mede parado
}

// ---------------- DECISAO CENTRAL ----------------
void combate(byte linha) {
  unsigned long agora = millis();

  // 0) Cinco segundos parado
  if (estado == ESPERANDO) {
    parar();
    if (agora - inicioEstado < ESPERA_INICIAL) {
      // >>> MUDANCA 4 de 4: chama acumularPiso (antes acumularBranco)
      if (agora - inicioEstado >= 1000) acumularPiso();   // 1 s para assentar
      return;
    }
    if (AUTO_CALIBRAR) { aplicarCalibracao(); linha = 0; }
    mudarEstado(BUSCANDO);
    ultimoLado = LADO_INICIAL;           // MUDANCA 5
    varreduraInicial = true;
    inicioVarredura = agora;
#if ESTRATEGIA == 3
    if (!linha) iniciarContorno(T_FINTA_GIRO, T_FINTA_ARCO, T_FINTA_VOLTA);
#endif
    return;
  }

  // 1) LINHA: interrompe qualquer coisa, inclusive manobra e ataque
  if (linha && estado != FUGINDO) {
    mudarEstado(FUGINDO);
    planejarFuga(linha);
  }
  if (estado == FUGINDO) {
    if (executarFuga(linha)) {
      semAtaque = true;
      inicioSemAtaque = agora;
      ultimaDist = 100;
      varreduraInicial = false;          // MUDANCA 5: apos a fuga, busca normal
      mudarEstado(BUSCANDO);
    }
    return;
  }

  // 2) Manobra em andamento
  if (estado == MANOBRA) {
    if (!executarManobra()) return;
    mudarEstado(BUSCANDO);
  }

  // 3) Oponente
  if (semAtaque && agora - inicioSemAtaque >= T_SEM_ATAQUE) semAtaque = false;
  float e = semAtaque ? -1 : distLado(true);
  float d = semAtaque ? -1 : distLado(false);

  if (e > 0 || d > 0) {
    varreduraInicial = false;            // MUDANCA 5: achou, encerra a varredura
#if ESTRATEGIA == 2
    static unsigned long ultimaEsquiva = 0;
    static bool jaEsquivou = false;
    bool deFrente = (US1_FUNCIONA && US2_FUNCIONA) ? (e > 0 && d > 0) : true;
    float perto = (e > 0 && d > 0) ? min(e, d) : max(e, d);
    if (deFrente && perto <= DIST_ESQUIVA &&
        (!jaEsquivou || agora - ultimaEsquiva >= T_ENTRE_ESQUIVAS)) {
      jaEsquivou = true;
      ultimaEsquiva = agora;
      iniciarContorno(T_ESQ_GIRO, T_ESQ_ARCO, T_ESQ_VOLTA);
      return;
    }
#endif
    atacar(e, d);
    return;
  }

  // 4) Perdeu o oponente: empurra se estava colado, senao gira para o lado dele
  if (estado == ATACANDO || estado == ALINHANDO) mudarEstado(PERDIDO);
  if (estado == PERDIDO) {
    unsigned long t = millis() - inicioEstado;
    if (ultimaDist <= DIST_COLADO && t < 400) { frente(VEL_ATAQUE); return; }
    if (t < 900) { girar(ultimoLado, VEL_GIRO); return; }
    mudarEstado(BUSCANDO);
  }

  // 5) Busca
  buscar();
}

// ===================== MONITOR E TESTES =====================
void imprimirDados() {
  static unsigned long ultimo = 0;
  if (millis() - ultimo < 300) return;
  ultimo = millis();
  const char* rotulo[5] = {"FC=", "FE=", "FD=", "TE=", "TD="};
  for (byte i = 0; i < 5; i++) {
    Serial.print(rotulo[i]);
    Serial.print(valorIR[i]);
    Serial.print(naLinha[i] ? F(" LINHA  ") : F("  "));
  }
  for (byte i = 0; i < 2; i++) {
    Serial.print(i == 0 ? F("| US1") : F("| US2"));
    Serial.print((i == 0) == US1_E_ESQUERDO ? F(" esq=") : F(" dir="));
    if (leituraReal[i] < 0) Serial.print(F("sem eco "));
    else { Serial.print(leituraReal[i], 0); Serial.print(F("cm ")); }
  }
  Serial.println(NOME[estado]);
}

// MODO 2: espera 3 s e repete FRENTE, RE, GIRA ESQ, GIRA DIR (rodas NO AR)
void testarMotores() {
  static byte anterior = 255;
  if (millis() < 3000) return;
  byte passo = ((millis() - 3000) / 1000) % 8;
  if (passo == anterior) return;
  anterior = passo;
  switch (passo) {
    case 0: Serial.println(F("FRENTE"));   frente(120);     break;
    case 2: Serial.println(F("RE"));       frente(-120);    break;
    case 4: Serial.println(F("GIRA ESQ")); girar(-1, 120);  break;
    case 6: Serial.println(F("GIRA DIR")); girar(1, 120);   break;
    default: parar();
  }
}

// ===================== SETUP E LOOP =====================
void setup() {
  Serial.begin(115200);
  const byte saidas[] = {M1_LPWM, M1_RPWM, M2_LPWM, M2_RPWM,
                         M1_L_EN, M1_R_EN, M2_L_EN, M2_R_EN, 2, 7};
  for (byte i = 0; i < sizeof(saidas); i++) {
    pinMode(saidas[i], OUTPUT);
    digitalWrite(saidas[i], LOW);
  }
  pinMode(ECHO[0], INPUT);
  pinMode(ECHO[1], INPUT);
  PCICR  |= _BV(PCIE2) | _BV(PCIE0);   // interrupcao dos ECHO
  PCMSK2 |= _BV(PCINT20);              // D4
  PCMSK0 |= _BV(PCINT0);               // D8

  parar();                             // PWM zero antes de habilitar
#if MODO != 1                          // no MODO 1 os motores ficam desligados
  digitalWrite(M1_L_EN, HIGH); digitalWrite(M1_R_EN, HIGH);
  digitalWrite(M2_L_EN, HIGH); digitalWrite(M2_R_EN, HIGH);
#endif
  inicioEstado = millis();             // comeca a contar os 5 s
}

void loop() {
#if MODO == 2
  testarMotores();
#else
  byte linha = lerSensoresIR();
  lerUltrassonicos();
  #if MODO == 0
  combate(linha);
  #else
  (void)linha;
  #endif
  #if MODO == 1 || DEBUG
  imprimirDados();
  #endif
#endif
}
