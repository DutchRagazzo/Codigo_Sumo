
/*
  VON BONAPARTE - Robo de Sumo Autonomo
  Arduino Uno R3 / ATmega328P

  PRIORIDADES:
  1) BORDA
  2) FUGA / ATAQUE
  3) MANOBRA
  4) ATAQUE NORMAL
  5) BUSCA

  Piso preto = seguro.
  Linha branca = borda.
*/

#include <Arduino.h>

// #####################################################################
// CONFIGURACAO
// #####################################################################

#define MODO 0
// 0 = COMBATE | 1 = SENSORES | 2 = TESTAR MOTORES

#define ESTRATEGIA 1
// 1 = ATAQUE DIRETO | 2 = ESQUIVA | 3 = FINTA

#define DEBUG 1

const bool US_ESQUERDO_ATIVO = true;
const bool US_DIREITO_ATIVO  = true;

const int LADO_MANOBRA = 1;
const int LADO_INICIAL = 1;

// ---------------- VELOCIDADES ----------------

const int VEL_ATAQUE      = 255;
const int VEL_BUSCA       = 130;
const int VEL_GIRO        = 160;
const int VEL_RE          = 220;
const int VEL_GIRO_FUGA   = 180;
const int VEL_AVANCO_FUGA = 200;
const int VEL_MANOBRA     = 200;
const int VEL_ARCO_LENTO  = 90;

// ---------------- TEMPOS ----------------

const unsigned long ESPERA_INICIAL = 5000;

// Fuga da linha
const unsigned long T_RE       = 300;
const unsigned long T_RE_MAX   = 600;
const unsigned long T_GIRO     = 320;
const unsigned long T_GIRO_180 = 480;
const unsigned long T_AVANCO   = 220;
const unsigned long T_SEM_ATAQUE = 700;

// Busca
const unsigned long T_BUSCA_FRENTE = 250;
const unsigned long T_BUSCA_GIRO   = 90;
const unsigned long T_BUSCA_PAUSA  = 70;
const unsigned long T_VARREDURA_INICIAL = 2000;

// Ataque durante a fuga
const unsigned long T_FUGA_ANTES_AVANCO = 5000;
const float DIST_AVANCO_DURANTE_FUGA = 16.0;

// Estrategia 2: esquiva
const unsigned long T_ESQ_GIRO  = 180;
const unsigned long T_ESQ_ARCO  = 350;
const unsigned long T_ESQ_VOLTA = 260;
const unsigned long T_ENTRE_ESQUIVAS = 3000;

// Estrategia 3: finta
const unsigned long T_FINTA_GIRO  = 150;
const unsigned long T_FINTA_ARCO  = 450;
const unsigned long T_FINTA_VOLTA = 280;

// ---------------- ULTRASSONICOS ----------------

const float DIST_MIN     = 2.0;
const float DIST_MAX     = 30.0;
const float DIST_ESQUIVA = 12.0;
const float DIST_COLADO  = 10.0;
const float DIF_ALINHAR  = 4.0;

const unsigned long INTERVALO_PING = 30;
const unsigned long TIMEOUT_ECO_US = 25000UL;

const byte LEITURAS_US_CONFIRMAR = 2;
const byte FALHAS_US_INVALIDAR   = 2;

// ---------------- SENSORES IR ----------------

// Ordem: FC, FE, FD, TE, TD.
// Valor menor que o limite = BRANCO.

const int LIMITE_BRANCO[5] = {120, 69, 82, 120, 92};

const int HISTERESE_IR = 2;
const byte LEITURAS_PARA_CONFIRMAR = 2;

// ---------------- MOTORES ----------------

const bool MOTOR1_E_ESQUERDO = true;
const bool INVERTER_M1 = false;
const bool INVERTER_M2 = true;

// #####################################################################
// CONFIGURACAO INTERNA
// #####################################################################

const byte PINO_IR[5] = {A0, A1, A2, A3, A4};

const byte TRIG[2] = {7, 2};
const byte ECHO[2] = {8, 4};

const bool US_ATIVO[2] = {
  US_ESQUERDO_ATIVO,
  US_DIREITO_ATIVO
};

const byte M1_L_EN = 10;
const byte M1_R_EN = 11;
const byte M1_LPWM = 3;
const byte M1_RPWM = 5;

const byte M2_L_EN = 12;
const byte M2_R_EN = 13;
const byte M2_LPWM = 6;
const byte M2_RPWM = 9;

// Bits dos sensores
const byte FC = 1;
const byte FE = 2;
const byte FD = 4;
const byte TE = 8;
const byte TD = 16;

const byte DIANTEIROS = FC | FE | FD;
const byte TRASEIROS = TE | TD;

// Tipos de estado
enum Estado {
  ESPERANDO,
  BUSCANDO,
  ATACANDO,
  ALINHANDO,
  PERDIDO,
  MANOBRA,
  FUGINDO
};

enum StatusUS {
  US_SEM_ECO,
  US_ABAIXO_MIN,
  US_ACIMA_MAX,
  US_AGUARDA,
  US_OK
};

struct Passo {
  int esq;
  int dir;
  unsigned long ms;
};

// #####################################################################
// MOTORES
// #####################################################################

void motor(byte rpwm, byte lpwm, int vel, bool inverter) {

  if (inverter) vel = -vel;

  vel = constrain(vel, -255, 255);

  if (vel >= 0) {
    analogWrite(lpwm, 0);
    analogWrite(rpwm, vel);
  } else {
    analogWrite(rpwm, 0);
    analogWrite(lpwm, -vel);
  }
}

void mover(int esq, int dir) {

  motor(
    M1_RPWM,
    M1_LPWM,
    MOTOR1_E_ESQUERDO ? esq : dir,
    INVERTER_M1
  );

  motor(
    M2_RPWM,
    M2_LPWM,
    MOTOR1_E_ESQUERDO ? dir : esq,
    INVERTER_M2
  );
}

void frente(int v) {
  mover(v, v);
}

void girar(int lado, int v) {
  mover(lado * v, -lado * v);
}

void parar() {
  mover(0, 0);
}

// #####################################################################
// SENSORES INFRAVERMELHOS
// #####################################################################

int valorIR[5] = {0, 0, 0, 0, 0};

bool naLinha[5] = {
  false, false, false, false, false
};

byte confirmaIR[5] = {0, 0, 0, 0, 0};

int lerMediana(byte pino) {

  analogRead(pino);

  int a = analogRead(pino);
  int b = analogRead(pino);
  int c = analogRead(pino);

  return max(min(a, b), min(max(a, b), c));
}

byte lerSensoresIR() {

  byte mascaraLinha = 0;

  for (byte i = 0; i < 5; i++) {

    valorIR[i] = lerMediana(PINO_IR[i]);

    int limite = LIMITE_BRANCO[i];

    if (naLinha[i]) {
      limite += HISTERESE_IR;
    }

    bool branco = valorIR[i] < limite;

    if (branco) {

      if (confirmaIR[i] < LEITURAS_PARA_CONFIRMAR) {
        confirmaIR[i]++;
      }

    } else {
      confirmaIR[i] = 0;
    }

    naLinha[i] =
      (confirmaIR[i] >= LEITURAS_PARA_CONFIRMAR);

    if (naLinha[i]) {
      mascaraLinha |= (1 << i);
    }
  }

  return mascaraLinha;
}

// #####################################################################
// SENSORES ULTRASSONICOS
// #####################################################################

volatile unsigned long ecoInicio[2] = {0, 0};
volatile unsigned long ecoDuracao[2] = {0, 0};

volatile bool ecoPronto[2] = {false, false};

void tratarEco(byte i) {

  if (digitalRead(ECHO[i])) {

    ecoInicio[i] = micros();

  } else if (ecoInicio[i] != 0) {

    ecoDuracao[i] = micros() - ecoInicio[i];
    ecoInicio[i] = 0;
    ecoPronto[i] = true;
  }
}

ISR(PCINT0_vect) {
  tratarEco(0);
}

ISR(PCINT2_vect) {
  tratarEco(1);
}

float distancia[2] = {-1.0, -1.0};
float leituraReal[2] = {-1.0, -1.0};

StatusUS statusUS[2] = {
  US_SEM_ECO,
  US_SEM_ECO
};

byte validasSeguidas[2] = {0, 0};
byte falhasSeguidas[2] = {0, 0};

void registrarUS(byte i, float d) {

  leituraReal[i] = d;

  bool valida = (d >= DIST_MIN && d <= DIST_MAX);

  if (valida) {

    falhasSeguidas[i] = 0;

    if (validasSeguidas[i] < LEITURAS_US_CONFIRMAR) {
      validasSeguidas[i]++;
    }

    if (validasSeguidas[i] >= LEITURAS_US_CONFIRMAR) {

      distancia[i] = d;
      statusUS[i] = US_OK;

    } else {

      statusUS[i] = US_AGUARDA;
    }

  } else {

    if (d < 0) {
      statusUS[i] = US_SEM_ECO;

    } else if (d < DIST_MIN) {
      statusUS[i] = US_ABAIXO_MIN;

    } else {
      statusUS[i] = US_ACIMA_MAX;
    }

    if (falhasSeguidas[i] < FALHAS_US_INVALIDAR) {
      falhasSeguidas[i]++;
    }

    if (falhasSeguidas[i] >= FALHAS_US_INVALIDAR) {

      distancia[i] = -1.0;
      validasSeguidas[i] = 0;

    } else if (distancia[i] < 0) {

      validasSeguidas[i] = 0;
    }
  }
}

void lerUltrassonicos() {

  static unsigned long ultimoPing = 0;
  static byte s = 0;
  static bool disparado = false;

  if (millis() - ultimoPing < INTERVALO_PING) {
    return;
  }

  if (disparado) {

    noInterrupts();

    bool ok = ecoPronto[s];
    unsigned long dur = ecoDuracao[s];

    ecoPronto[s] = false;
    ecoInicio[s] = 0;

    interrupts();

    registrarUS(
      s,
      (ok && dur <= TIMEOUT_ECO_US)
        ? dur / 58.0
        : -1.0
    );
  }

  s ^= 1;

  ultimoPing = millis();
  disparado = false;

  if (!US_ATIVO[s]) return;

  if (digitalRead(ECHO[s])) {
    registrarUS(s, -1.0);
    return;
  }

  noInterrupts();

  ecoPronto[s] = false;
  ecoInicio[s] = 0;

  interrupts();

  digitalWrite(TRIG[s], LOW);
  delayMicroseconds(2);

  digitalWrite(TRIG[s], HIGH);
  delayMicroseconds(10);

  digitalWrite(TRIG[s], LOW);

  disparado = true;
}

float distLado(bool esquerdo) {

  byte i = esquerdo ? 0 : 1;

  return US_ATIVO[i] ? distancia[i] : -1.0;
}

// #####################################################################
// ESTADOS
// #####################################################################

const char* const NOME[] = {
  "ESPERANDO",
  "BUSCANDO",
  "ATACANDO",
  "ALINHANDO",
  "PERDIDO",
  "MANOBRA",
  "FUGINDO"
};

Estado estado = ESPERANDO;

unsigned long inicioEstado = 0;

int ultimoLado = 1;
float ultimaDist = 100;

bool varreduraInicial = false;
unsigned long inicioVarredura = 0;

void mudarEstado(Estado novo) {

  if (novo == estado) return;

  estado = novo;
  inicioEstado = millis();

#if DEBUG
  Serial.print(F(">> "));
  Serial.println(NOME[novo]);
#endif
}

// #####################################################################
// FUGA DA LINHA
// #####################################################################

Passo fuga[2];

byte nFuga = 0;
byte passoFuga = 0;

unsigned long inicioPasso = 0;

bool fugaDaFrente = false;

byte linhaAnterior = 0;

bool semAtaque = false;
unsigned long inicioSemAtaque = 0;

void planejarFuga(byte m) {

  passoFuga = 0;
  nFuga = 1;

  inicioPasso = millis();

  fugaDaFrente = false;
  linhaAnterior = m;

  if (m & DIANTEIROS) {

    fugaDaFrente = true;
    nFuga = 2;

    fuga[0] = {-VEL_RE, -VEL_RE, T_RE};

    int lado = ultimoLado;
    unsigned long t = T_GIRO_180;

    if ((m & FE) && !(m & FD)) {
      lado = 1;
      t = T_GIRO;
    }

    if ((m & FD) && !(m & FE)) {
      lado = -1;
      t = T_GIRO;
    }

    fuga[1] = {
      lado * VEL_GIRO_FUGA,
      -lado * VEL_GIRO_FUGA,
      t
    };

  } else {

    const int V = VEL_AVANCO_FUGA;

    if ((m & TE) && (m & TD)) {
      fuga[0] = {V, V, T_AVANCO};

    } else if (m & TE) {
      fuga[0] = {V, V / 2, T_AVANCO};

    } else {
      fuga[0] = {V / 2, V, T_AVANCO};
    }
  }

#if DEBUG
  Serial.print(F("LINHA (TD TE FD FE FC) = "));
  Serial.println(m, BIN);
#endif
}

bool executarFuga(byte m) {

  unsigned long agora = millis();

  bool dandoRe = fugaDaFrente && passoFuga == 0;

  bool novaNaFrente =
    (m & DIANTEIROS) &&
    !(linhaAnterior & DIANTEIROS);

  linhaAnterior = m;

  if (novaNaFrente && !dandoRe) {
    planejarFuga(m);
  }

  if (agora - inicioPasso >= fuga[passoFuga].ms) {

    bool estendeRe =
      fugaDaFrente &&
      passoFuga == 0 &&
      (m & DIANTEIROS) &&
      !(m & TRASEIROS) &&
      agora - inicioPasso < T_RE_MAX;

    if (!estendeRe) {

      if (passoFuga + 1 < nFuga) {

        passoFuga++;
        inicioPasso = agora;

      } else if (!m) {

        return true;

      } else {

        planejarFuga(m);
      }
    }
  }

  mover(
    fuga[passoFuga].esq,
    fuga[passoFuga].dir
  );

  return false;
}

// #####################################################################
// ESQUIVA E FINTA
// #####################################################################

Passo roteiro[3];

byte passoManobra = 0;
unsigned long inicioManobra = 0;

void iniciarContorno(
  unsigned long tGiro,
  unsigned long tArco,
  unsigned long tVolta
) {

  const int L = LADO_MANOBRA;
  const int V = VEL_MANOBRA;
  const int B = VEL_ARCO_LENTO;

  roteiro[0] = {L * V, -L * V, tGiro};

  roteiro[1] = {
    L > 0 ? B : V,
    L > 0 ? V : B,
    tArco
  };

  roteiro[2] = {-L * V, L * V, tVolta};

  passoManobra = 0;
  inicioManobra = millis();

  ultimoLado = -L;

  mudarEstado(MANOBRA);
}

bool executarManobra() {

  if (millis() - inicioManobra >= roteiro[passoManobra].ms) {

    if (++passoManobra >= 3) {
      return true;
    }

    inicioManobra = millis();
  }

  mover(
    roteiro[passoManobra].esq,
    roteiro[passoManobra].dir
  );

  return false;
}

// #####################################################################
// ATAQUE
// #####################################################################

void atacar(float e, float d) {

  bool veE = e > 0;
  bool veD = d > 0;

  const bool doisSensores =
    US_ESQUERDO_ATIVO && US_DIREITO_ATIVO;

  ultimaDist =
    (veE && veD) ? min(e, d) :
    (veE ? e : d);

  if (veE && veD) {

    mudarEstado(ATACANDO);

    if (e + DIF_ALINHAR < d) {

      ultimoLado = -1;

      mover(
        VEL_ATAQUE * 2 / 3,
        VEL_ATAQUE
      );

    } else if (d + DIF_ALINHAR < e) {

      ultimoLado = 1;

      mover(
        VEL_ATAQUE,
        VEL_ATAQUE * 2 / 3
      );

    } else {

      frente(VEL_ATAQUE);
    }

  } else {

    ultimoLado = veE ? -1 : 1;

    if (!doisSensores) {

      mudarEstado(ATACANDO);
      frente(VEL_ATAQUE);

      return;
    }

    mudarEstado(ALINHANDO);

    if (veE) {
      mover(VEL_ATAQUE / 2, VEL_ATAQUE);
    } else {
      mover(VEL_ATAQUE, VEL_ATAQUE / 2);
    }
  }
}

// #####################################################################
// BUSCA
// #####################################################################

void buscar() {

  if (varreduraInicial) {

    unsigned long tv = millis() - inicioVarredura;

    if (tv < T_VARREDURA_INICIAL) {

      if (
        tv % (T_BUSCA_GIRO + T_BUSCA_PAUSA)
        < T_BUSCA_GIRO
      ) {

        girar(ultimoLado, VEL_GIRO);

      } else {

        parar();
      }

      return;
    }

    varreduraInicial = false;
  }

  const unsigned long P =
    T_BUSCA_GIRO + T_BUSCA_PAUSA;

  unsigned long t =
    (millis() - inicioEstado) %
    (T_BUSCA_FRENTE + 8 * P);

  if (t < T_BUSCA_FRENTE) {

    frente(VEL_BUSCA);

  } else if (
    (t - T_BUSCA_FRENTE) % P < T_BUSCA_GIRO
  ) {

    girar(ultimoLado, VEL_GIRO);

  } else {

    parar();
  }
}

// #####################################################################
// DECISAO CENTRAL
// #####################################################################

void combate(byte linha) {

  unsigned long agora = millis();

  // 0) ESPERA INICIAL

  if (estado == ESPERANDO) {

    parar();

    if (agora - inicioEstado < ESPERA_INICIAL) {
      return;
    }

    mudarEstado(BUSCANDO);

    ultimoLado = LADO_INICIAL;

    varreduraInicial = true;
    inicioVarredura = agora;

#if ESTRATEGIA == 3

    if (!linha) {

      iniciarContorno(
        T_FINTA_GIRO,
        T_FINTA_ARCO,
        T_FINTA_VOLTA
      );
    }

#endif

    return;
  }

  // 1) BORDA: PRIORIDADE ABSOLUTA

  if (linha && estado != FUGINDO) {

    mudarEstado(FUGINDO);

    planejarFuga(linha);
  }

  // 2) FUGA E POSSIVEL ATAQUE DURANTE A FUGA

  if (estado == FUGINDO) {

    float e = distLado(true);
    float d = distLado(false);

    bool alvoProximo =
      (e > 0 && e < DIST_AVANCO_DURANTE_FUGA) ||
      (d > 0 && d < DIST_AVANCO_DURANTE_FUGA);

    // Somente depois de 5 segundos no estado FUGINDO.
    // Se nao houver linha detectada, pode atacar.
    // A leitura IR continua sendo feita a cada loop.

    if (
      !linha &&
      agora - inicioEstado >= T_FUGA_ANTES_AVANCO &&
      alvoProximo
    ) {

      frente(255);

      return;
    }

    // Sem alvo proximo, continua executando a fuga.

    if (executarFuga(linha)) {

      semAtaque = true;
      inicioSemAtaque = agora;

      ultimaDist = 100;

      varreduraInicial = false;

      mudarEstado(BUSCANDO);
    }

    return;
  }

  // 3) MANOBRA EM ANDAMENTO

  if (estado == MANOBRA) {

    if (!executarManobra()) {
      return;
    }

    mudarEstado(BUSCANDO);
  }

  // 4) VERIFICACAO DO OPONENTE

  if (
    semAtaque &&
    agora - inicioSemAtaque >= T_SEM_ATAQUE
  ) {

    semAtaque = false;
  }

  float e = semAtaque ? -1 : distLado(true);
  float d = semAtaque ? -1 : distLado(false);

  if (e > 0 || d > 0) {

    varreduraInicial = false;

#if ESTRATEGIA == 2

    static unsigned long ultimaEsquiva = 0;
    static bool jaEsquivou = false;

    bool deFrente =
      (US_ESQUERDO_ATIVO && US_DIREITO_ATIVO)
      ? (e > 0 && d > 0)
      : true;

    float perto =
      (e > 0 && d > 0)
      ? min(e, d)
      : max(e, d);

    if (
      deFrente &&
      perto <= DIST_ESQUIVA &&
      (!jaEsquivou ||
       agora - ultimaEsquiva >= T_ENTRE_ESQUIVAS)
    ) {

      jaEsquivou = true;
      ultimaEsquiva = agora;

      iniciarContorno(
        T_ESQ_GIRO,
        T_ESQ_ARCO,
        T_ESQ_VOLTA
      );

      return;
    }

#endif

    atacar(e, d);

    return;
  }

  // 5) PERDEU O OPONENTE

  if (estado == ATACANDO || estado == ALINHANDO) {
    mudarEstado(PERDIDO);
  }

  if (estado == PERDIDO) {

    unsigned long t = millis() - inicioEstado;

    if (ultimaDist <= DIST_COLADO && t < 400) {

      frente(VEL_ATAQUE);

      return;
    }

    if (t < 900) {

      girar(ultimoLado, VEL_GIRO);

      return;
    }

    mudarEstado(BUSCANDO);
  }

  // 6) BUSCA NORMAL
  // Sem alvo, procura. Nunca avanca automaticamente.

  buscar();
}

// #####################################################################
// MONITOR SERIAL
// #####################################################################

void imprimirUS(byte i) {

  if (!US_ATIVO[i]) {

    Serial.print(F("desligado"));

    return;
  }

  if (statusUS[i] == US_SEM_ECO) {

    Serial.print(F("sem eco"));

    return;
  }

  Serial.print(leituraReal[i], 0);
  Serial.print(F("cm "));

  switch (statusUS[i]) {

    case US_ABAIXO_MIN:
      Serial.print(F("[rejeitada: abaixo do minimo]"));
      break;

    case US_ACIMA_MAX:
      Serial.print(F("[rejeitada: acima do alcance]"));
      break;

    case US_AGUARDA:
      Serial.print(F("[aguardando 2a leitura]"));
      break;

    default:
      Serial.print(F("[OK]"));
      break;
  }
}

void imprimirDados() {

  static unsigned long ultimo = 0;

  if (millis() - ultimo < 300) {
    return;
  }

  ultimo = millis();

  const char* rotulo[5] = {
    "FC=", "FE=", "FD=", "TE=", "TD="
  };

  for (byte i = 0; i < 5; i++) {

    Serial.print(rotulo[i]);
    Serial.print(valorIR[i]);

    Serial.print(
      naLinha[i]
      ? F(" BRANCO/LINHA  ")
      : F("  ")
    );
  }

  Serial.println();

  Serial.print(F("US ESQ="));
  imprimirUS(0);

  Serial.print(F(" | US DIR="));
  imprimirUS(1);

  Serial.print(F(" | "));

  Serial.println(NOME[estado]);
}

// #####################################################################
// TESTE DOS MOTORES
// #####################################################################

void testarMotores() {

  static byte anterior = 255;

  if (millis() < 3000) {
    return;
  }

  byte passo = ((millis() - 3000) / 1000) % 8;

  if (passo == anterior) {
    return;
  }

  anterior = passo;

  switch (passo) {

    case 0:
      Serial.println(F("FRENTE"));
      frente(120);
      break;

    case 2:
      Serial.println(F("RE"));
      frente(-120);
      break;

    case 4:
      Serial.println(F("GIRA ESQ"));
      girar(-1, 120);
      break;

    case 6:
      Serial.println(F("GIRA DIR"));
      girar(1, 120);
      break;

    default:
      parar();
  }
}

// #####################################################################
// SETUP
// #####################################################################

void setup() {

  Serial.begin(115200);

  const byte saidas[] = {
    M1_LPWM, M1_RPWM,
    M2_LPWM, M2_RPWM,
    M1_L_EN, M1_R_EN,
    M2_L_EN, M2_R_EN,
    TRIG[0], TRIG[1]
  };

  for (byte i = 0; i < sizeof(saidas); i++) {

    pinMode(saidas[i], OUTPUT);

    digitalWrite(saidas[i], LOW);
  }

  pinMode(ECHO[0], INPUT);
  pinMode(ECHO[1], INPUT);

  PCICR |= _BV(PCIE2) | _BV(PCIE0);

  PCMSK2 |= _BV(PCINT20);
  PCMSK0 |= _BV(PCINT0);

  parar();

#if MODO != 1

  digitalWrite(M1_L_EN, HIGH);
  digitalWrite(M1_R_EN, HIGH);

  digitalWrite(M2_L_EN, HIGH);
  digitalWrite(M2_R_EN, HIGH);

#endif

  inicioEstado = millis();
}

// #####################################################################
// LOOP
// #####################################################################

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
