# Von Bonaparte: como o robô funciona

Robô de sumô autônomo com Arduino Uno, 2 motores (pontes H BTS7960), 5 sensores infravermelhos (IR) e 2 ultrassônicos HC-SR04.

## Ideia central

A cada volta do programa o robô lê os sensores e decide, nesta ordem:

1. **Estou vendo a linha?** Fugir.
2. **Estou no meio de uma manobra?** Terminar.
3. **Estou vendo o oponente?** Atacar.
4. **Nada disso?** Procurar.

## Menu (topo do código)

| Opção | Valores |
|---|---|
| `MODO` | 0 combate, 1 ver sensores (motores desligados), 2 testar motores (rodas no ar) |
| `ESTRATEGIA` | 1 ataque direto, 2 esquiva, 3 finta na largada |
| `US1_FUNCIONA`, `US2_FUNCIONA` | `false` desliga o sensor com defeito |
| `DEBUG` | 1 mostra mensagens no monitor (115200), 0 para competir |

## Pseudocódigo

```text
AO LIGAR
    motores parados
    esperar 5 segundos, medindo o branco para calibrar os IR
    SE estratégia 3 E não vejo linha: fazer a FINTA

REPETIR SEMPRE
    ler os 5 IR
    ler os ultrassônicos (um de cada vez, a cada 30 ms)

    SE algum IR vê a linha:
        FUGIR
    SENÃO SE estou fugindo:
        terminar a fuga
    SENÃO SE estou em manobra (esquiva ou finta):
        continuar a manobra
    SENÃO SE vejo o oponente (até 30 cm) E não acabei de fugir:
        SE estratégia 2 E ele está de frente a 12 cm ou menos E já pode esquivar:
            ESQUIVAR
        SENÃO:
            ATACAR
    SENÃO SE acabei de perder o oponente:
        PERDIDO
    SENÃO:
        BUSCAR
```

### FUGIR (prioridade máxima)

```text
SE os 5 IR veem a linha:
    parar (robô levantado ou calibração errada)

SENÃO SE algum sensor da FRENTE vê:
    dar ré por 0,3 s (até 0,6 s se a frente continuar na linha)
    SE foi o da esquerda: girar para a direita (0,32 s)
    SE foi o da direita:  girar para a esquerda (0,32 s)
    SENÃO:                giro longo (0,48 s)

SENÃO (só os de TRÁS):
    SE os dois:     avançar reto
    SE o esquerdo:  avançar curvando para a direita
    SE o direito:   avançar curvando para a esquerda

DEPOIS: ignorar o oponente por 0,7 s
```

Os sensores de trás nunca cancelam a ré obrigatória.

### ATACAR

```text
SE os dois ultrassônicos veem:
    SE um mede pelo menos 4 cm a menos: curvar para o lado dele
    SENÃO: avançar reto com força máxima

SE só um vê (os dois funcionando):
    avançar curvando para o lado dele

SE só existe um sensor funcionando:
    avançar reto
```

### PERDIDO

```text
SE ele estava a 10 cm ou menos: empurrar reto por 0,4 s
girar para o último lado visto até completar 0,9 s
SE não achou: BUSCAR
```

### BUSCAR

```text
avançar 0,25 s
repetir 8 vezes: girar 0,09 s, parar 0,07 s para medir
recomeçar
```

### ESQUIVA (estratégia 2) e FINTA (estratégia 3)

```text
girar para o lado -> contornar em arco -> virar de volta para o centro

ESQUIVA: 0,18 s + 0,35 s + 0,26 s  (no máximo uma a cada 3 s)
FINTA:   0,15 s + 0,45 s + 0,28 s  (só na largada)
```

A linha interrompe as duas. `LADO_MANOBRA` escolhe direita (1) ou esquerda (-1).

## Estados

| Estado | Significado |
|---|---|
| ESPERANDO | contando os 5 s |
| BUSCANDO | procurando |
| ATACANDO | empurrando |
| ALINHANDO | virando para o lado do sensor que viu |
| PERDIDO | acabou de perder o alvo |
| MANOBRA | esquiva ou finta |
| FUGINDO | saindo da linha |

## Sensores e ligações

| Peça | Pinos |
|---|---|
| IR frente centro, esquerda, direita | A0, A1, A2 |
| IR trás esquerda, direita | A3, A4 |
| US1 (TRIG, ECHO) | 2, 4 |
| US2 (TRIG, ECHO) | 7, 8 |
| Ponte H 1 (L_EN, R_EN, LPWM, RPWM) | 10, 11, 3, 5 |
| Ponte H 2 (L_EN, R_EN, LPWM, RPWM) | 12, 13, 6, 9 |

**Linha:** na largada, o limite de cada IR vira a leitura do branco + 25, então ligue com os 5 sensores no branco. É linha quando a leitura chega ao limite em duas leituras seguidas. Os valores abaixo são a reserva, usados com `AUTO_CALIBRAR = false`.

| Sensor | FC | FE | FD | TE | TD |
|---|---|---|---|---|---|
| Limite | 118 | 111 | 113 | 120 | 116 |

## Checklist antes da luta

- [ ] `MODO 0` e a estratégia escolhida
- [ ] Ligar com os 5 sensores no branco
- [ ] O robô recua ao chegar na borda
- [ ] Mão na frente de cada ultrassônico muda a leitura certa
- [ ] Rodas apoiando bem no chão
- [ ] Baterias carregadas e cabos presos
