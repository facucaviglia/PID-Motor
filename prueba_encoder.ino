/*
 * CONTROL PID PARA MOTOR DC
 * ESP32 - Arduino IDE 3.x (Nuevas funciones PWM)
 * Encoder: 4000 CPR
 * Motor: 12V nominal, 330 RPM nominal
 * Fuente: 24V limitada a 15V máximo al motor
 * Driver: L298N
 * 
 * CAMBIOS EN ESP32 3.x:
 * - ledcAttach(pin, freq, resolution) en lugar de ledcSetup + ledcAttachPin
 * - ledcWrite(pin, value) en lugar de ledcWrite(channel, value)
 * - No se necesita definir canales PWM
 * 
 * LIMITACIÓN DE VOLTAJE:
 * - Fuente: 24V
 * - Motor máximo: 15V
 * - PWM máximo: 159/255 (62.5% duty cycle)
 * 
 * OBJETIVO: Controlar la velocidad del motor con precisión usando PID
 */

// ==================== CONFIGURACIÓN DE PINES ====================
#define ENCODER_A 25
#define ENCODER_B 26

// Pines L298N
#define MOTOR_EN 5     // D5 - Enable (PWM para velocidad)
#define MOTOR_IN1 18   // D18 - Dirección 1
#define MOTOR_IN2 19   // D19 - Dirección 2

// Invertir dirección del motor si gira al revés
#define INVERT_MOTOR_DIRECTION false  // Cambia a false si invertiste los cables físicamente

// ==================== CONFIGURACIÓN PWM ====================
#define PWM_FREQ 20000      // 20 kHz
#define PWM_RESOLUTION 8    // 8 bits = 0-255

// ==================== CONSTANTES DEL SISTEMA ====================
#define ENCODER_CPR 4000.0  // Medido experimentalmente (promedio 3710)
#define MAX_RPM 330.0
#define SAMPLE_TIME 50  // ms - Tiempo de muestreo del PID

// Limitación de voltaje
#define SUPPLY_VOLTAGE 24.0   // Voltaje de alimentación L298N
#define MAX_MOTOR_VOLTAGE 15.0 // Voltaje máximo permitido al motor
#define MAX_PWM_VALUE (int)((MAX_MOTOR_VOLTAGE / SUPPLY_VOLTAGE) * 255.0) // = 159 (62.5% duty cycle)

// Compensación de zona muerta (deadband)
#define DEADBAND_PWM 150  // PWM mínimo para que el motor se mueva
#define DEADBAND_COMPENSATION false  // Activar compensación automática

// ==================== VARIABLES DEL ENCODER ====================
volatile long encoderCount = 0;
volatile int lastEncoded = 0;

// ==================== VARIABLES DE VELOCIDAD ====================
float currentRPM = 0.0;
float targetRPM = 0.0;
long lastCount = 0;
unsigned long lastTime = 0;

// ==================== PARÁMETROS PID ====================
float Kp = 3.0;    // Ganancia Proporcional
float Ki = 0.0;    // Ganancia Integral
float Kd = 0.0;    // Ganancia Derivativa

// ==================== VARIABLES PID ====================
float integral = 0.0;
float lastError = 0.0;
float output = 0.0;

// ==================== VARIABLES DE MONITOREO ====================
bool pidEnabled = true;
bool autoTuning = false;
bool plotterMode = false;  // Modo Serial Plotter
unsigned long lastPrintTime = 0;

// ==================== INTERRUPCIONES DEL ENCODER ====================
void IRAM_ATTR updateEncoder() {
  int MSB = digitalRead(ENCODER_A);
  int LSB = digitalRead(ENCODER_B);
  int encoded = (MSB << 1) | LSB;
  int sum = (lastEncoded << 2) | encoded;
  
  if(sum == 0b1101 || sum == 0b0100 || sum == 0b0010 || sum == 0b1011) encoderCount++;
  if(sum == 0b1110 || sum == 0b0111 || sum == 0b0001 || sum == 0b1000) encoderCount--;
  
  lastEncoded = encoded;
}

// ==================== SETUP ====================
void setup() {
  Serial.begin(115200);
  delay(1000);
  
  // Configurar encoder
  pinMode(ENCODER_A, INPUT_PULLUP);
  pinMode(ENCODER_B, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(ENCODER_A), updateEncoder, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENCODER_B), updateEncoder, CHANGE);
  
  // Configurar motor L298N con nuevas funciones ESP32 3.x
  pinMode(MOTOR_IN1, OUTPUT);
  pinMode(MOTOR_IN2, OUTPUT);

    // Estado seguro típico:
  digitalWrite(MOTOR_IN1, LOW);
  digitalWrite(MOTOR_IN2, LOW);

  // Si EN es activo-alto, esto lo apaga:
  digitalWrite(MOTOR_EN, LOW);
  
  // Nueva API de ESP32 3.x - ledcAttach en lugar de ledcSetup + ledcAttachPin
  ledcAttach(MOTOR_EN, PWM_FREQ, PWM_RESOLUTION);
  
  stopMotor();
  
  printWelcome();
  lastTime = millis();
}

// ==================== LOOP PRINCIPAL ====================
void loop() {
  unsigned long currentTime = millis();
  
  // Ejecutar PID cada SAMPLE_TIME ms
  if (currentTime - lastTime >= SAMPLE_TIME) {
    calculateRPM();
    
    if (pidEnabled) {
      runPID();
    }
    
    lastTime = currentTime;
  }
  
  // Mostrar información cada 200ms
  if (currentTime - lastPrintTime >= 200) {
    if (plotterMode) {
      printPlotterData();
    } else {
      printStatus();
    }
    lastPrintTime = currentTime;
  }
  
  // Procesar comandos
  processCommands();
}

// ==================== CÁLCULO DE VELOCIDAD ====================
void calculateRPM() {
  long currentCount = encoderCount;
  long deltaCount = currentCount - lastCount;
  float deltaTime = SAMPLE_TIME / 1000.0; // Convertir a segundos
  
  // Calcular RPM
  float revolutions = (float)deltaCount / ENCODER_CPR;
  currentRPM = (revolutions / deltaTime) * 60.0;
  
  lastCount = currentCount;
}

// ==================== CONTROL PID ====================
void runPID() {
  // Calcular error
  float error = targetRPM - currentRPM;
  
  // Término Proporcional
  float P = Kp * error;
  
  // Término Integral (con anti-windup limitado al PWM máximo)
  integral += error * (SAMPLE_TIME / 1000.0);
  // Anti-windup: limitar integral al rango de PWM permitido
  float maxIntegral = MAX_PWM_VALUE / (Ki + 0.001); // Evitar división por cero
  integral = constrain(integral, -maxIntegral, maxIntegral);
  float I = Ki * integral;
  
  // Término Derivativo
  float derivative = (error - lastError) / (SAMPLE_TIME / 1000.0);
  float D = Kd * derivative;
  
  // Salida total del PID - LIMITADA A MAX_PWM_VALUE (15V)
  output = P + I + D;
  output = constrain(output, -MAX_PWM_VALUE, MAX_PWM_VALUE); // ← PROTECCIÓN 15V
  
  // Aplicar salida al motor (ya limitada)
  int pwm = (int)output; // Ya está limitado, no necesita constrain adicional
  setMotor(pwm);
  
  lastError = error;
}

// ==================== CONTROL DEL MOTOR L298N ====================
void setMotor(int speed) {
  // DOBLE PROTECCIÓN: Limitar a MAX_PWM_VALUE para no exceder 15V
  speed = constrain(speed, -MAX_PWM_VALUE, MAX_PWM_VALUE);
  
  // Verificación adicional de seguridad
  if (abs(speed) > MAX_PWM_VALUE) {
    Serial.println("¡ADVERTENCIA! Intento de exceder 15V bloqueado");
    speed = (speed > 0) ? MAX_PWM_VALUE : -MAX_PWM_VALUE;
  }
  
  // COMPENSACIÓN DE ZONA MUERTA (Deadband Compensation)
  if (DEADBAND_COMPENSATION && speed != 0) {
    // Mapear el rango útil: 0-MAX_PWM → DEADBAND_PWM-MAX_PWM
    int sign = (speed > 0) ? 1 : -1;
    int absSpeed = abs(speed);
    
    // Mapeo lineal del rango útil
    // absSpeed: 0 → MAX_PWM se mapea a: DEADBAND_PWM → MAX_PWM
    int mappedSpeed = map(absSpeed, 0, MAX_PWM_VALUE, DEADBAND_PWM, MAX_PWM_VALUE);
    speed = sign * mappedSpeed;
    
    // Asegurar que no exceda el máximo
    speed = constrain(speed, -MAX_PWM_VALUE, MAX_PWM_VALUE);
  }
  
  // Invertir dirección si está configurado
  if (INVERT_MOTOR_DIRECTION) {
    speed = -speed;
  }
  
  if (speed > 0) {
    // Sentido horario
    digitalWrite(MOTOR_IN1, HIGH);
    digitalWrite(MOTOR_IN2, LOW);
    ledcWrite(MOTOR_EN, speed);  // PWM en EN (nunca > 159)
  } else if (speed < 0) {
    // Sentido antihorario
    digitalWrite(MOTOR_IN1, LOW);
    digitalWrite(MOTOR_IN2, HIGH);
    ledcWrite(MOTOR_EN, -speed);  // PWM en EN (nunca > 159)
  } else {
    // Freno
    digitalWrite(MOTOR_IN1, LOW);
    digitalWrite(MOTOR_IN2, LOW);
    ledcWrite(MOTOR_EN, 0);
  }
}

void stopMotor() {
  setMotor(0);
  integral = 0;
  lastError = 0;
  output = 0;
}

// ==================== COMANDOS SERIALES ====================
void processCommands() {
  if (Serial.available() > 0) {
    String cmd = Serial.readStringUntil('\n');
    cmd.trim();
    
    // Comandos especiales primero (para evitar conflictos)
    if (cmd == "PLOT" || cmd == "plot") {
      plotterMode = !plotterMode;
      if (plotterMode) {
        Serial.println("\n>>> MODO SERIAL PLOTTER ACTIVADO <<<");
        Serial.println("Abre: Herramientas > Serial Plotter");
        Serial.println("Leyenda:");
        Serial.println("  - Target: Velocidad objetivo");
        Serial.println("  - Current: Velocidad actual");
        Serial.println("  - Error: Diferencia (Target - Current)");
        Serial.println("  - PWM: Señal de control (escalada)");
        Serial.println("  - Upper/Lower: Banda de ±5% tolerancia\n");
      } else {
        Serial.println("\n>>> MODO SERIAL PLOTTER DESACTIVADO <<<\n");
      }
    }
    
    // Info detallada
    else if (cmd == "INFO" || cmd == "info") {
      printDetailedInfo();
    }
    
    // Test rápido
    else if (cmd == "TEST" || cmd == "test") {
      runTestSequence();
    }
    
    // Comando de velocidad: V100 = 100 RPM
    else if (cmd.startsWith("V") || cmd.startsWith("v")) {
      float rpm = cmd.substring(1).toFloat();
      targetRPM = constrain(rpm, -MAX_RPM, MAX_RPM);
      pidEnabled = true;  // Activar PID automáticamente al poner velocidad
      Serial.print("\n>>> RPM Objetivo: ");
      Serial.print(targetRPM, 1);
      Serial.println(" <<<\n");
    }
    
    // Stop - Freno completo
    else if (cmd == "S" || cmd == "s") {
      targetRPM = 0;
      pidEnabled = false;  // Desactivar PID
      stopMotor();
      Serial.println("\n>>> MOTOR DETENIDO Y PID DESACTIVADO <<<\n");
    }
    
    // Ajustar Kp
    else if (cmd.startsWith("P") || cmd.startsWith("p")) {
      Kp = cmd.substring(1).toFloat();
      Serial.print("\n>>> Kp = ");
      Serial.print(Kp, 3);
      Serial.println(" <<<\n");
      resetPID();
    }
    
    // Ajustar Ki
    else if (cmd.startsWith("I") || cmd.startsWith("i")) {
      Ki = cmd.substring(1).toFloat();
      Serial.print("\n>>> Ki = ");
      Serial.print(Ki, 3);
      Serial.println(" <<<\n");
      resetPID();
    }
    
    // Ajustar Kd
    else if (cmd.startsWith("D") || cmd.startsWith("d")) {
      Kd = cmd.substring(1).toFloat();
      Serial.print("\n>>> Kd = ");
      Serial.print(Kd, 3);
      Serial.println(" <<<\n");
      resetPID();
    }
    
    // Toggle PID
    else if (cmd == "T" || cmd == "t") {
      pidEnabled = !pidEnabled;
      if (!pidEnabled) stopMotor();
      Serial.print("\n>>> PID: ");
      Serial.print(pidEnabled ? "ACTIVADO" : "DESACTIVADO");
      Serial.println(" <<<\n");
    }
    
    // Reset PID
    else if (cmd == "R" || cmd == "r") {
      resetPID();
      Serial.println("\n>>> PID RESETEADO <<<\n");
    }
    
    // Mostrar info
    else if (cmd == "H" || cmd == "h" || cmd == "?") {
      printHelp();
    }
  }
}

void resetPID() {
  integral = 0;
  lastError = 0;
  output = 0;
}

// ==================== VISUALIZACIÓN ====================
void printWelcome() {
  Serial.println("\n╔═══════════════════════════════════════════════════╗");
  Serial.println("║         CONTROL PID - MOTOR DC CON ENCODER       ║");
  Serial.println("╚═══════════════════════════════════════════════════╝");
  Serial.println("\nConfiguracion:");
  Serial.print("  • CPR: "); Serial.println(ENCODER_CPR);
  Serial.print("  • RPM Max: "); Serial.println(MAX_RPM);
  Serial.print("  • Tiempo muestreo: "); Serial.print(SAMPLE_TIME); Serial.println(" ms");
  Serial.print("  • Motor invertido: "); Serial.println(INVERT_MOTOR_DIRECTION ? "SI" : "NO");
  Serial.println("\nLimitacion de voltaje:");
  Serial.print("  • Voltaje fuente: "); Serial.print(SUPPLY_VOLTAGE); Serial.println(" V");
  Serial.print("  • Voltaje max motor: "); Serial.print(MAX_MOTOR_VOLTAGE); Serial.println(" V");
  Serial.print("  • PWM maximo: "); Serial.print(MAX_PWM_VALUE); Serial.print("/255 (");
  Serial.print((MAX_PWM_VALUE/255.0)*100, 1); Serial.println("%)");
  Serial.println("\nParametros PID iniciales:");
  Serial.print("  • Kp = "); Serial.println(Kp, 3);
  Serial.print("  • Ki = "); Serial.println(Ki, 3);
  Serial.print("  • Kd = "); Serial.println(Kd, 3);
  
  if (INVERT_MOTOR_DIRECTION) {
    Serial.println("\n⚠ AVISO: Direccion del motor invertida por software");
    Serial.println("  Si prefieres, puedes invertir los cables fisicamente");
    Serial.println("  y cambiar INVERT_MOTOR_DIRECTION a false\n");
  }
  
  printHelp();
}

void printHelp() {
  Serial.println("\n━━━━━━━━━━━━━━━ COMANDOS ━━━━━━━━━━━━━━━━");
  Serial.println("Vxxx    - Velocidad objetivo (ej: V100) [Activa PID]");
  Serial.println("S       - STOP: Detener motor y desactivar PID");
  Serial.println("Px.xx   - Ajustar Kp (ej: P1.5)");
  Serial.println("Ix.xx   - Ajustar Ki (ej: I0.3)");
  Serial.println("Dx.xx   - Ajustar Kd (ej: D0.05)");
  Serial.println("T       - Toggle PID ON/OFF");
  Serial.println("R       - Reset PID");
  Serial.println("PLOT    - Toggle Serial Plotter");
  Serial.println("H o ?   - Mostrar esta ayuda");
  Serial.println("INFO    - Informacion detallada");
  Serial.println("TEST    - Ejecutar secuencia de prueba");
  Serial.println("━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━\n");
}

void printStatus() {
  if (targetRPM != 0 || abs(currentRPM) > 2) {
    float error = targetRPM - currentRPM;
    
    Serial.print("Target: ");
    Serial.print(targetRPM, 1);
    Serial.print(" | Actual: ");
    Serial.print(currentRPM, 1);
    Serial.print(" | Error: ");
    Serial.print(error, 1);
    Serial.print(" | PWM: ");
    Serial.print((int)output);
    Serial.print(" | I: ");
    Serial.println(integral, 2);
  }
}

void printPlotterData() {
  // Formato para Serial Plotter: cada variable separada por tab o espacio
  // El plotter automáticamente detecta las etiquetas
  
  float error = targetRPM - currentRPM;
  float pwmScaled = (output / MAX_PWM_VALUE) * 100; // Escalar PWM a 0-100 para mejor visualización
  float upperBound = targetRPM * 1.05; // Banda superior (+5%)
  float lowerBound = targetRPM * 0.95; // Banda inferior (-5%)
  
  // Imprimir en formato: Label:Valor
  Serial.print("Target:");
  Serial.print(targetRPM);
  Serial.print(",");
  
  Serial.print("Current:");
  Serial.print(currentRPM);
  Serial.print(",");
  
  Serial.print("Error:");
  Serial.print(error);
  Serial.print(",");
  
  Serial.print("PWM:");
  Serial.print(pwmScaled);
  Serial.print(",");
  
  Serial.print("Upper:");
  Serial.print(upperBound);
  Serial.print(",");
  
  Serial.print("Lower:");
  Serial.println(lowerBound);
}

void printDetailedInfo() {
  Serial.println("\n╔═══════════════════════════════════════════════════╗");
  Serial.println("║              INFORMACIÓN DETALLADA                ║");
  Serial.println("╚═══════════════════════════════════════════════════╝");
  Serial.println("\n--- VELOCIDAD ---");
  Serial.print("RPM Objetivo: "); Serial.println(targetRPM, 2);
  Serial.print("RPM Actual: "); Serial.println(currentRPM, 2);
  Serial.print("Error: "); Serial.println(targetRPM - currentRPM, 2);
  
  Serial.println("\n--- PID ---");
  Serial.print("Estado: "); Serial.println(pidEnabled ? "ACTIVADO" : "DESACTIVADO");
  Serial.print("Kp = "); Serial.println(Kp, 3);
  Serial.print("Ki = "); Serial.println(Ki, 3);
  Serial.print("Kd = "); Serial.println(Kd, 3);
  Serial.print("Integral acumulada: "); Serial.println(integral, 3);
  Serial.print("Salida PWM: "); Serial.print((int)output);
  Serial.print("/"); Serial.print(MAX_PWM_VALUE);
  Serial.print(" ("); Serial.print((abs((int)output)/(float)MAX_PWM_VALUE)*100, 1); Serial.println("%)");
  Serial.print("Voltaje estimado motor: "); 
  Serial.print((abs((int)output)/(float)MAX_PWM_VALUE) * MAX_MOTOR_VOLTAGE, 2);
  Serial.println(" V");
  
  Serial.println("\n--- LIMITACIÓN DE VOLTAJE ---");
  Serial.print("Voltaje fuente: "); Serial.print(SUPPLY_VOLTAGE); Serial.println(" V");
  Serial.print("Voltaje MAX permitido: "); Serial.print(MAX_MOTOR_VOLTAGE); Serial.println(" V");
  Serial.print("PWM MAX permitido: "); Serial.print(MAX_PWM_VALUE); Serial.println("/255");
  Serial.print("Duty cycle MAX: "); Serial.print((MAX_PWM_VALUE/255.0)*100, 1); Serial.println("%");
  Serial.print("¿Motor protegido?: "); 
  Serial.println((abs((int)output) <= MAX_PWM_VALUE) ? "✓ SI" : "✗ NO - ALERTA");
  
  Serial.println("\n--- ENCODER ---");
  Serial.print("Pulsos totales: "); Serial.println(encoderCount);
  Serial.print("CPR: "); Serial.println(ENCODER_CPR);
  Serial.print("Revoluciones: "); Serial.println(encoderCount / ENCODER_CPR, 3);
  
  Serial.println("\n━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━\n");
}

// ==================== TEST ====================
void runTestSequence() {
  // Guardar modo anterior y activar plotter durante test
  bool previousMode = plotterMode;
  plotterMode = true;
  
  Serial.println("\n╔═══════════════════════════════════════════════════╗");
  Serial.println("║           SECUENCIA DE PRUEBA PID                ║");
  Serial.println("╚═══════════════════════════════════════════════════╝\n");
  Serial.println(">>> ABRE EL SERIAL PLOTTER AHORA <<<");
  Serial.println("Herramientas > Serial Plotter\n");
  delay(3000); // Dar tiempo para abrir el plotter
  
  float testSpeeds[] = {150, 250, 350, -100, -250, 200};
  int numTests = 6;
  
  for (int i = 0; i < numTests; i++) {
    targetRPM = testSpeeds[i];
    unsigned long testStart = millis();
    
    while (millis() - testStart < 5000) { // 5 segundos por prueba
      unsigned long currentTime = millis();
      
      if (currentTime - lastTime >= SAMPLE_TIME) {
        calculateRPM();
        if (pidEnabled) runPID();
        lastTime = currentTime;
      }
      
      if (currentTime - lastPrintTime >= 100) { // 100ms para mejor resolución en plotter
        printPlotterData();
        lastPrintTime = currentTime;
      }
      
      if (Serial.available() > 0) {
        Serial.read(); // Limpiar buffer
        break; // Permitir interrumpir
      }
    }
  }
  
  targetRPM = 0;
  stopMotor();
  plotterMode = previousMode; // Restaurar modo anterior
  
  if (!plotterMode) {
    Serial.println("\n>>> SECUENCIA COMPLETADA <<<");
    Serial.println("Analiza los graficos en el Serial Plotter\n");
  }
}

/*
 * ╔═══════════════════════════════════════════════════════════════╗
 * ║              GUÍA DE SINTONIZACIÓN PID                        ║
 * ╚═══════════════════════════════════════════════════════════════╝
 * 
 * MÉTODO ZIEGLER-NICHOLS (Simplificado):
 * 
 * PASO 1: Encontrar Ku (Ganancia Crítica)
 *   1. Establece Ki=0 y Kd=0
 *   2. Envía comando: V100
 *   3. Aumenta Kp gradualmente (P1, P2, P3...)
 *   4. Cuando el sistema oscile constantemente, ese Kp es Ku
 * 
 * PASO 2: Medir Tu (Período de Oscilación)
 *   - Cuenta el tiempo entre picos de oscilación (en segundos)
 * 
 * PASO 3: Calcular valores PID:
 *   Kp = 0.6 * Ku
 *   Ki = 1.2 * Ku / Tu
 *   Kd = 0.075 * Ku * Tu
 * 
 * AJUSTE FINO MANUAL:
 *   - Si hay OVERSHOOT (rebasa el target): Reduce Kp o aumenta Kd
 *   - Si es muy LENTO: Aumenta Kp
 *   - Si hay ERROR PERMANENTE: Aumenta Ki
 *   - Si OSCILA mucho: Reduce Kp y Ki, aumenta Kd
 * 
 * EJEMPLO DE SINTONIZACIÓN:
 *   1. Envía: P0  I0  D0     (resetear todo)
 *   2. Envía: V100            (velocidad de prueba)
 *   3. Envía: P1              (empezar con Kp=1)
 *   4. Observa respuesta, ajusta incrementalmente
 *   5. Una vez estable con solo P, agrega I: I0.1
 *   6. Finalmente agrega D: D0.05
 * 
 * TIPS:
 *   - Empieza siempre con valores bajos
 *   - Aumenta de a poco (0.1, 0.2, 0.5...)
 *   - Usa TEST para ver respuesta completa
 *   - Guarda los valores que funcionen bien
 */