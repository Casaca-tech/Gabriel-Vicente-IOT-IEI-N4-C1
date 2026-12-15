// Maqueta educativa: no usar para controlar una barrera real.
#if !defined(__AVR_ATmega328P__)
#error "Este sketch es solo para Arduino Uno con ATmega328P."
#endif
#include <SPI.h>
#include <MFRC522.h>
#include <SoftwareSerial.h>
#include <Servo.h>

const byte PIN_SS = 6, PIN_RST = 7, PIN_TRIG = 2, PIN_ECHO = 3;
const unsigned long MUESTREO_MS = 100, LIBRE_MS = 1500;
const int DISTANCIA_DETECCION_CM = 20, DISTANCIA_LIBRE_CM = 30;
const byte PIN_SERVO = 5;
const int ANGULO_CERRADO = 0, ANGULO_ABIERTO = 90;
// Sin tarjetas autorizadas. Sustituye la cadena vacia por el UID leido.
const char *const TARJETAS_PERMITIDAS[] = { "250A1902" };
const size_t CANTIDAD = sizeof(TARJETAS_PERMITIDAS) / sizeof(TARJETAS_PERMITIDAS[0]);

MFRC522 lector(PIN_SS, PIN_RST);
Servo barrera;
bool barreraAbierta = false;
// Prueba de laboratorio: RXD HC-05 desde A1 por divisor; TXD HC-05 a A0.
SoftwareSerial bluetooth(A0, A1);
char comandoBt[24];
byte longitudBt = 0;
bool descartarBt = false;
unsigned long aperturaEmergenciaDesde = 0;
bool emergenciaAbierta = false;
enum Estado { ESPERAR_VEHICULO, ESPERAR_TARJETA, ESPERAR_DESPEJE };
Estado estado = ESPERAR_VEHICULO;
int distanciaCm = -1, distanciaDetectadaCm = -1;
unsigned long ultimoSensor = 0, despejadoDesde = 0;
bool zonaLibreEnCurso = false;
unsigned long ultimoCambioBarreraMs = 0;

// Este valor es una orden al servo; no es una medicion de posicion fisica.
void informarBarrera() {
  if (barreraAbierta) {
    Serial.print(F("ESTADO|ORDEN_ABRIR|")); Serial.println(ultimoCambioBarreraMs);
    bluetooth.print(F("ESTADO|ORDEN_ABRIR|")); bluetooth.println(ultimoCambioBarreraMs);
  } else {
    Serial.print(F("ESTADO|ORDEN_CERRAR|")); Serial.println(ultimoCambioBarreraMs);
    bluetooth.print(F("ESTADO|ORDEN_CERRAR|")); bluetooth.println(ultimoCambioBarreraMs);
  }
}

bool tarjetaPermitida(const char *uid) {
  for (size_t i = 0; i < CANTIDAD; i++)
    if (strcmp(uid, TARJETAS_PERMITIDAS[i]) == 0) return true;
  return false;
}

void leerTarjeta() {
  if (!lector.PICC_IsNewCardPresent() || !lector.PICC_ReadCardSerial()) return;
  char uid[21];
  const char hex[] = "0123456789ABCDEF";
  byte n = lector.uid.size;
  if (n > 10) n = 10;
  for (byte i = 0; i < n; i++) {
    uid[2 * i] = hex[lector.uid.uidByte[i] >> 4];
    uid[2 * i + 1] = hex[lector.uid.uidByte[i] & 15];
  }
  uid[2 * n] = '\0';
  lector.PICC_HaltA();
  lector.PCD_StopCrypto1();
  if (!n) return;
  if (estado != ESPERAR_TARJETA) {
    Serial.println(F("Primero acerque un vehiculo a 20 cm o menos."));
    return;
  }
  bool permitida = tarjetaPermitida(uid);
  const char *resultado = permitida ? "Autorizado" : "Denegado";
  Serial.print(F("EVENTO|")); Serial.print(uid); Serial.print('|'); Serial.println(resultado);
  bluetooth.print(F("EVENTO|")); bluetooth.print(uid);
  bluetooth.print('|'); bluetooth.println(resultado);
  if (permitida) {
    barrera.write(ANGULO_ABIERTO);
    barreraAbierta = true;
    ultimoCambioBarreraMs = millis();
    Serial.println(F("Tarjeta autorizada. Orden de apertura enviada al servo."));
    informarBarrera();
  }
  else Serial.println(F("Tarjeta rechazada. No se abre la barrera."));
  estado = ESPERAR_DESPEJE;
  zonaLibreEnCurso = false;
  Serial.println(F("Esperando que la zona quede libre para el siguiente vehiculo."));
}

void medirDistancia(unsigned long ahora) {
  // Congela la distancia detectada hasta decidir la tarjeta.
  if (estado == ESPERAR_TARJETA || (unsigned long)(ahora - ultimoSensor) < MUESTREO_MS) return;
  ultimoSensor = ahora;
  digitalWrite(PIN_TRIG, LOW); delayMicroseconds(2);
  digitalWrite(PIN_TRIG, HIGH); delayMicroseconds(10); digitalWrite(PIN_TRIG, LOW);
  unsigned long duracion = pulseIn(PIN_ECHO, HIGH, 25000UL);
  distanciaCm = duracion ? (int)(duracion / 58UL) : -1;
  bool valida = distanciaCm >= 2 && distanciaCm <= 400;
  if (estado == ESPERAR_VEHICULO && valida && distanciaCm <= DISTANCIA_DETECCION_CM) {
    distanciaDetectadaCm = distanciaCm;
    estado = ESPERAR_TARJETA;
    Serial.print(F("Vehiculo detectado a ")); Serial.print(distanciaDetectadaCm);
    Serial.println(F(" cm. Acerque una tarjeta."));
  } else if (estado == ESPERAR_DESPEJE) {
    if (!valida || distanciaCm < DISTANCIA_LIBRE_CM) zonaLibreEnCurso = false;
    else if (!zonaLibreEnCurso) { zonaLibreEnCurso = true; despejadoDesde = ahora; }
    else if ((unsigned long)(ahora - despejadoDesde) >= LIBRE_MS &&
             (!emergenciaAbierta || (unsigned long)(ahora - aperturaEmergenciaDesde) >= 5000UL)) {
      if (barreraAbierta) {
        barrera.write(ANGULO_CERRADO);
        barreraAbierta = false;
        ultimoCambioBarreraMs = millis();
        Serial.println(F("Zona libre. Orden de cierre enviada al servo."));
        informarBarrera();
      }
      estado = ESPERAR_VEHICULO;
      emergenciaAbierta = false;
      zonaLibreEnCurso = false;
      Serial.println(F("Listo para el siguiente vehiculo."));
    }
  }
}

void setup() {
  pinMode(PIN_TRIG, OUTPUT); digitalWrite(PIN_TRIG, LOW);
  pinMode(PIN_ECHO, INPUT);
  Serial.begin(9600);
  barrera.write(ANGULO_CERRADO);
  barrera.attach(PIN_SERVO);
  bluetooth.begin(9600);
  // En esta prueba se habilita recepcion; comprobar compatibilidad con RFID.
  SPI.begin(); pinMode(10, OUTPUT); lector.PCD_Init();
  Serial.println(F("Peaje maqueta. Acerque un vehiculo a 20 cm o menos."));
  Serial.println(F("HC-05: envio por A1 a 9600 baudios; RXD mediante divisor."));
  Serial.println(F("Los UID permitidos se configuran en TARJETAS_PERMITIDAS."));
  Serial.println(F("Servo habilitado en D5."));
  informarBarrera();
}

void loop() {
  while (bluetooth.available()) {
    char c = (char)bluetooth.read();
    if (c == '\n') {
      comandoBt[longitudBt] = '\0';
      if (!descartarBt && strcmp(comandoBt, "PRUEBA_ABRIR") == 0) {
        barrera.write(ANGULO_ABIERTO);
        barreraAbierta = true;
        ultimoCambioBarreraMs = millis();
        emergenciaAbierta = true;
        aperturaEmergenciaDesde = millis();
        estado = ESPERAR_DESPEJE;
        zonaLibreEnCurso = false;
        Serial.println(F("PRUEBA: orden recibida; apertura solicitada."));
        bluetooth.println(F("PRUEBA|ORDEN_RECIBIDA"));
        informarBarrera();
      } else if (!descartarBt && strcmp(comandoBt, "CONSULTAR_ESTADO") == 0) {
        informarBarrera();
      }
      longitudBt = 0; descartarBt = false;
    } else if (c != '\r') {
      if (!descartarBt && longitudBt < sizeof(comandoBt) - 1) comandoBt[longitudBt++] = c;
      else descartarBt = true;
    }
  }
  medirDistancia(millis());
  leerTarjeta();
  if (Serial.available()) {
    char comando = Serial.read();
    if (comando == 'd' || comando == 'D') {
      Serial.print(F("Distancia cm: ")); Serial.println(distanciaCm);
    }
    if (comando == 't' || comando == 'T') {
      bluetooth.println(F("PRUEBA|Bluetooth"));
      Serial.println(F("Prueba enviada al HC-05. No genera un registro."));
    }
  }
}
