#include <Arduino.h>
#include <pthread.h>
#include <sched.h>
#include <time.h>
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>
#include <math.h>

#define PIN_LED_ALARME     5
#define TEMP_ERRO          -127.0f

#define PERIODO_AQ_MS      2000
#define TEMPO_CONV_12B_MS  800
#define DEADLINE_AQ_US     2000000LL
#define DEADLINE_ALARME_US 100000LL
#define SETPOINT_INICIAL   35.0f

byte addrCuba[8] = { 0x28, 0x8A, 0x84, 0xC0, 0x00, 0x00, 0x00, 0xD6 };
byte addrRes[8]  = { 0x28, 0xA8, 0xB1, 0xBB, 0x00, 0x00, 0x00, 0x64 };
byte addrAmb[8]  = { 0x28, 0xBA, 0x6D, 0xBB, 0x00, 0x00, 0x00, 0x2E };

static long long tempoMonotonicoUs() {
  struct timespec ts;
  clock_gettime(CLOCK_MONOTONIC, &ts);
  return ((long long)ts.tv_sec * 1000000LL) + (ts.tv_nsec / 1000LL);
}

static void sleepRelativoUs(long us) {
  struct timespec req;
  req.tv_sec  = us / 1000000L;
  req.tv_nsec = (us % 1000000L) * 1000L;
  nanosleep(&req, NULL);
}

static void sleepRelativoMs(long ms) {
  struct timespec req;
  req.tv_sec  = ms / 1000;
  req.tv_nsec = (ms % 1000) * 1000000L;
  nanosleep(&req, NULL);
}

static void sleepAteUs(long long alvoUs) {
  long long agora = tempoMonotonicoUs();
  long long restanteUs = alvoUs - agora;
  if (restanteUs > 0) {
    struct timespec req;
    req.tv_sec  = (time_t)(restanteUs / 1000000LL);
    req.tv_nsec = (long)((restanteUs % 1000000LL) * 1000LL);
    nanosleep(&req, NULL);
  }
}

static unsigned long baudAtual = 0;
static int ultimoRxReset = -1;

static void setBaudS1(unsigned long baud) {
  if (baudAtual == baud) {
    return;
  }
  if (baudAtual != 0) {
    Serial1.end();
  }
  Serial1.begin(baud);
  baudAtual = baud;
  sleepRelativoUs(2000);
  while (Serial1.available() > 0) {
    Serial1.read();
  }
}

static int s1Transfer(byte tx) {
  while (Serial1.available() > 0) {
    Serial1.read();
  }
  Serial1.write(tx);
  Serial1.flush();

  long long t0 = tempoMonotonicoUs();
  while (Serial1.available() == 0) {
    if ((tempoMonotonicoUs() - t0) > 25000LL) {
      return -1;
    }
    sleepRelativoUs(150);
  }
  return Serial1.read();
}

static bool owReset() {
  setBaudS1(9600);
  int rx = s1Transfer(0xF0);
  ultimoRxReset = rx;
  setBaudS1(115200);
  return (rx > 0 && rx != 0xF0 && rx != 0xFF);
}

static void owWriteBit(int b) {
  s1Transfer(b ? 0xFF : 0x00);
}

static int owReadBit() {
  int rx = s1Transfer(0xFF);
  return (rx == 0xFF) ? 1 : 0;
}

static void owWriteByte(byte v) {
  for (int i = 0; i < 8; i++) {
    owWriteBit(v & 0x01);
    v >>= 1;
  }
}

static byte owReadByte() {
  byte v = 0;
  for (int i = 0; i < 8; i++) {
    if (owReadBit()) {
      v |= (byte)(1 << i);
    }
  }
  return v;
}

static byte owCrc8(const byte *addr, byte len) {
  byte crc = 0;
  while (len--) {
    byte inbyte = *addr++;
    for (byte i = 8; i; i--) {
      byte mix = (crc ^ inbyte) & 0x01;
      crc >>= 1;
      if (mix) crc ^= 0x8C;
      inbyte >>= 1;
    }
  }
  return crc;
}

static void dsConfig12BitTodos() {
  if (!owReset()) return;
  owWriteByte(0xCC);
  owWriteByte(0x4E);
  owWriteByte(0x00);
  owWriteByte(0x00);
  owWriteByte(0x7F);
}

static bool dsIniciarConversaoTodos() {
  if (!owReset()) return false;
  owWriteByte(0xCC);
  owWriteByte(0x44);
  return true;
}

static float dsLerTempC(const byte addr[8], int *codErro) {
  for (int tentativa = 0; tentativa < 2; tentativa++) {
    if (!owReset()) {
      *codErro = 1;
      continue;
    }

    owWriteByte(0x55);
    for (int i = 0; i < 8; i++) {
      owWriteByte(addr[i]);
    }
    owWriteByte(0xBE);

    byte data[9];
    bool todosZero = true;
    bool todosFF   = true;
    for (int i = 0; i < 9; i++) {
      data[i] = owReadByte();
      if (data[i] != 0x00) todosZero = false;
      if (data[i] != 0xFF) todosFF   = false;
    }

    if (todosZero || todosFF) {
      *codErro = 2;
      continue;
    }
    if (owCrc8(data, 8) != data[8]) {
      *codErro = 3;
      continue;
    }

    *codErro = 0;
    int16_t raw = (int16_t)(((uint16_t)data[1] << 8) | (uint16_t)data[0]);
    return (float)raw / 16.0f;
  }
  return TEMP_ERRO;
}

typedef struct {
  unsigned long ciclo;
  float tempCuba;
  float tempRes;
  float tempAmb;
  bool falhaCuba;
  bool falhaRes;
  bool falhaAmb;
  int errCuba;
  int errRes;
  int errAmb;
  int rxReset;
  long long tInicioUs;
  long long tFimUs;
  long long intervaloUs;
  long long duracaoUs;
} PacoteAquisicao;

typedef struct {
  PacoteAquisicao aq;
  float setpoint;
  bool alarmeAtivo;
  bool motivoTempAlta;
  bool motivoFalha;
  long long latenciaAlarmeUs;
  bool deadlineAqOk;
  bool deadlineAlarmeOk;
} RelatorioSerial;

template <typename T, int N>
struct FilaRT {
  T buffer[N];
  int head;
  int tail;
  int count;
  pthread_mutex_t mtx;
  pthread_cond_t  cond;

  FilaRT() : head(0), tail(0), count(0) {
    pthread_mutex_init(&mtx, NULL);
    pthread_cond_init(&cond, NULL);
  }

  bool send(const T &item) {
    pthread_mutex_lock(&mtx);
    bool ok = false;
    if (count < N) {
      buffer[tail] = item;
      tail = (tail + 1) % N;
      count++;
      ok = true;
      pthread_cond_signal(&cond);
    }
    pthread_mutex_unlock(&mtx);
    return ok;
  }

  void receiveBlocking(T &item) {
    pthread_mutex_lock(&mtx);
    while (count == 0) {
      pthread_cond_wait(&cond, &mtx);
    }
    item = buffer[head];
    head = (head + 1) % N;
    count--;
    pthread_mutex_unlock(&mtx);
  }

  bool receiveNonBlocking(T &item) {
    pthread_mutex_lock(&mtx);
    bool ok = false;
    if (count > 0) {
      item = buffer[head];
      head = (head + 1) % N;
      count--;
      ok = true;
    }
    pthread_mutex_unlock(&mtx);
    return ok;
  }
};

FilaRT<PacoteAquisicao, 5>  filaAlarme;
FilaRT<RelatorioSerial, 10> filaSerial;

pthread_mutex_t mtxSetpoint = PTHREAD_MUTEX_INITIALIZER;
float setpointGlobal = SETPOINT_INICIAL;

static bool leituraInvalida(float t) {
  return (isnan(t) || t <= (TEMP_ERRO + 0.5f) || t < -55.0f || t > 125.0f);
}

void* taskAquisicao(void *arg) {
  (void)arg;
  dsConfig12BitTodos();

  long long proximoDespertarUs = tempoMonotonicoUs();
  unsigned long ciclo = 0;
  long long tInicioAnterior = 0;

  while (true) {
    long long tInicio = tempoMonotonicoUs();
    ciclo++;

    bool busOk = dsIniciarConversaoTodos();
    int rxInicio = ultimoRxReset;
    sleepRelativoMs(TEMPO_CONV_12B_MS);

    int eCuba = 1, eRes = 1, eAmb = 1;
    float tCuba = busOk ? dsLerTempC(addrCuba, &eCuba) : TEMP_ERRO;
    float tRes  = busOk ? dsLerTempC(addrRes,  &eRes)  : TEMP_ERRO;
    float tAmb  = busOk ? dsLerTempC(addrAmb,  &eAmb)  : TEMP_ERRO;

    long long tFim = tempoMonotonicoUs();

    PacoteAquisicao pacote;
    pacote.ciclo       = ciclo;
    pacote.tempCuba    = tCuba;
    pacote.tempRes     = tRes;
    pacote.tempAmb     = tAmb;
    pacote.falhaCuba   = leituraInvalida(tCuba);
    pacote.falhaRes    = leituraInvalida(tRes);
    pacote.falhaAmb    = leituraInvalida(tAmb);
    pacote.errCuba     = eCuba;
    pacote.errRes      = eRes;
    pacote.errAmb      = eAmb;
    pacote.rxReset     = rxInicio;
    pacote.tInicioUs   = tInicio;
    pacote.tFimUs      = tFim;
    pacote.intervaloUs = (ciclo > 1) ? (tInicio - tInicioAnterior) : 0;
    pacote.duracaoUs   = tFim - tInicio;

    tInicioAnterior = tInicio;

    filaAlarme.send(pacote);

    proximoDespertarUs += (long long)PERIODO_AQ_MS * 1000LL;
    sleepAteUs(proximoDespertarUs);
  }
  return NULL;
}

void* taskAlarme(void *arg) {
  (void)arg;
  PacoteAquisicao pacote;

  while (true) {
    filaAlarme.receiveBlocking(pacote);

    pthread_mutex_lock(&mtxSetpoint);
    float spAtual = setpointGlobal;
    pthread_mutex_unlock(&mtxSetpoint);

    bool motivoFalha    = pacote.falhaCuba || pacote.falhaRes || pacote.falhaAmb;
    bool motivoTempAlta = (!pacote.falhaCuba) && (pacote.tempCuba > spAtual);
    bool alarmeAtivo    = motivoFalha || motivoTempAlta;

    digitalWrite(PIN_LED_ALARME, alarmeAtivo ? HIGH : LOW);
    long long tLed = tempoMonotonicoUs();

    RelatorioSerial rel;
    rel.aq               = pacote;
    rel.setpoint         = spAtual;
    rel.alarmeAtivo      = alarmeAtivo;
    rel.motivoTempAlta   = motivoTempAlta;
    rel.motivoFalha      = motivoFalha;
    rel.latenciaAlarmeUs = tLed - pacote.tFimUs;
    rel.deadlineAqOk     = (pacote.duracaoUs <= DEADLINE_AQ_US);
    rel.deadlineAlarmeOk = (!alarmeAtivo) || (rel.latenciaAlarmeUs <= DEADLINE_ALARME_US);

    filaSerial.send(rel);
  }
  return NULL;
}

void* taskSerial(void *arg) {
  (void)arg;
  RelatorioSerial rel;
  char cmdBuf[32];
  int cmdIdx = 0;
  char linha[256];
  bool pedirDiag = false;

  Serial.println("ciclo,t_cuba,t_res,t_amb,setpoint,falha_cuba,falha_res,falha_amb,alarme,intervalo_us,duracao_us,latencia_us,dl_aq_ok,dl_al_ok");

  while (true) {
    if (filaSerial.receiveNonBlocking(rel)) {
      snprintf(linha, sizeof(linha),
               "%lu,%.2f,%.2f,%.2f,%.2f,%d,%d,%d,%d,%lld,%lld,%lld,%d,%d",
               rel.aq.ciclo,
               rel.aq.falhaCuba ? -999.0f : rel.aq.tempCuba,
               rel.aq.falhaRes  ? -999.0f : rel.aq.tempRes,
               rel.aq.falhaAmb  ? -999.0f : rel.aq.tempAmb,
               rel.setpoint,
               rel.aq.falhaCuba ? 1 : 0,
               rel.aq.falhaRes  ? 1 : 0,
               rel.aq.falhaAmb  ? 1 : 0,
               rel.alarmeAtivo  ? 1 : 0,
               rel.aq.intervaloUs,
               rel.aq.duracaoUs,
               rel.latenciaAlarmeUs,
               rel.deadlineAqOk ? 1 : 0,
               rel.deadlineAlarmeOk ? 1 : 0);
      Serial.println(linha);

      if ((rel.aq.ciclo == 1 && rel.motivoFalha) || pedirDiag) {
        snprintf(linha, sizeof(linha),
                 "# DIAG rxReset=0x%02X | errCuba=%d errRes=%d errAmb=%d (0=OK 1=Reset 2=SemResp 3=CRC)",
                 (rel.aq.rxReset >= 0) ? (rel.aq.rxReset & 0xFF) : 0xFF,
                 rel.aq.errCuba, rel.aq.errRes, rel.aq.errAmb);
        Serial.println(linha);
        pedirDiag = false;
      }
    }

    while (Serial.available() > 0) {
      char c = (char)Serial.read();
      if (c == '\n' || c == '\r') {
        if (cmdIdx > 0) {
          cmdBuf[cmdIdx] = '\0';
          const char *ptr = cmdBuf;
          while (*ptr == ' ') ptr++;
          if (strncmp(ptr, "DIAG", 4) == 0 || strncmp(ptr, "diag", 4) == 0) {
            pedirDiag = true;
          } else {
            if (strncmp(ptr, "SET ", 4) == 0 || strncmp(ptr, "set ", 4) == 0) {
              ptr += 4;
            }
            float novoSp = (float)atof(ptr);
            if (novoSp > 0.0f && novoSp <= 100.0f) {
              pthread_mutex_lock(&mtxSetpoint);
              setpointGlobal = novoSp;
              pthread_mutex_unlock(&mtxSetpoint);
              snprintf(linha, sizeof(linha), "# Setpoint atualizado para %.2f C", novoSp);
              Serial.println(linha);
            } else {
              Serial.println("# Comando invalido. Use: SET 38.5 ou DIAG");
            }
          }
          cmdIdx = 0;
        }
      } else if (cmdIdx < (int)sizeof(cmdBuf) - 1) {
        cmdBuf[cmdIdx++] = c;
      }
    }

    sleepRelativoMs(20);
  }
  return NULL;
}

static void criarTarefaRT(pthread_t *th, void* (*fn)(void*), int prioridade) {
  pthread_attr_t attr;
  struct sched_param param;
  pthread_attr_init(&attr);
  pthread_attr_setinheritsched(&attr, PTHREAD_EXPLICIT_SCHED);
  pthread_attr_setschedpolicy(&attr, SCHED_FIFO);
  param.sched_priority = prioridade;
  pthread_attr_setschedparam(&attr, &param);

  if (pthread_create(th, &attr, fn, NULL) != 0) {
    pthread_create(th, NULL, fn, NULL);
  }
  pthread_attr_destroy(&attr);
}

void setup() {
  Serial.begin(115200);
  while (!Serial) { delay(10); }

  pinMode(PIN_LED_ALARME, OUTPUT);
  digitalWrite(PIN_LED_ALARME, LOW);

  setBaudS1(115200);

  pthread_t thAlarme, thAquisicao, thSerial;
  criarTarefaRT(&thAlarme,    taskAlarme,    30);
  criarTarefaRT(&thAquisicao, taskAquisicao, 20);
  criarTarefaRT(&thSerial,    taskSerial,    10);
}

void loop() {
  sleepRelativoMs(1000);
}