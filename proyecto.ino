// ==========================================
// PINES DE MOTORES
// ==========================================
#define MotorDerAtras 6
#define MotorDerAdelante 11
#define MotorIzqAtras 10
#define MotorIzqAdelante 5

// ==========================================
// PINES DE SENSORES 
// ==========================================
#define InfraIzq A7
#define InfraDer A5
#define InfraAtras A6

#define TRIG 4
#define ECHO 2

// --- VARIABLES DE SUPERVIVENCIA Y DOMO ---
int tiempoEsperaInicio = 5000; // 5 segundos de espera y calibración inicial
float radioDomo = 15;        // Radio del domo en cm (67 cm / 2)
int tiempoPorCm = 25;          // Milisegundos que tarda tu robot en avanzar 1 cm (¡DEBES AJUSTAR ESTE VALOR!)
const int MARGEN_COLOR = 500;  // Diferencia de lectura para considerar que pisó blanco

// Variables para guardar la zona segura
int negroIzq = 0;
int negroDer = 0;
int negroAtras = 0;

// Velocidad base reducida para movimientos más lentos y controlados
int velocidad = 100; 

// Distancia en centímetros a la que el robot considera que hay un oponente
const int DISTANCIA_ATAQUE = 45; 

// --- VARIABLES PARA BÚSQUEDA OSCILATORIA ---
int direccionBusqueda = 1; // 1 = Derecha, -1 = Izquierda
bool objetivoPrevio = false; 

float factorAmortiguacion = 0.75; // Reduce la velocidad al 75% en cada rebote
int maxVelocidadGiro = 100; 
int velocidadGiroAct = maxVelocidadGiro; // Inicia con la velocidad base (130)
int minVelocidadGiro = 40;        // Límite para que los motores no se queden sin fuerza

void setup() {
  Serial.begin(9600); 
  
  pinMode(InfraIzq, INPUT);
  pinMode(InfraDer, INPUT);
  pinMode(InfraAtras, INPUT);

  pinMode(TRIG, OUTPUT); 
  pinMode(ECHO, INPUT);  
  
  pinMode(MotorDerAtras, OUTPUT);
  pinMode(MotorDerAdelante, OUTPUT);
  pinMode(MotorIzqAtras, OUTPUT);
  pinMode(MotorIzqAdelante, OUTPUT);

  // --- RUTINA DE CALIBRACIÓN Y ESPERA ---
  Serial.println("Calibrando sensores sobre negro...");
  long sumaIzq = 0, sumaDer = 0, sumaAtras = 0;
  
  // Calculamos cuántas iteraciones de 100ms caben en el tiempo de espera
  int iteraciones = tiempoEsperaInicio / 100;
  
  for(int i = 0; i < iteraciones; i++) {
    sumaIzq += analogRead(InfraIzq);
    sumaDer += analogRead(InfraDer);
    sumaAtras += analogRead(InfraAtras);
    delay(100); 
  }
  
  negroIzq = sumaIzq / iteraciones;
  negroDer = sumaDer / iteraciones;
  negroAtras = sumaAtras / iteraciones;
  
  Serial.println("Calibración lista. ¡Modo combate!");
}

// Función auxiliar que hace un solo disparo (ping)
int disparoUltrasonico() {
  digitalWrite(TRIG, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG, LOW);
  
  long duracion = pulseIn(ECHO, HIGH, 30000); 
  if (duracion == 0) return 999; 
  return duracion * 0.0343 / 2;
}

// Nueva función de medición con FILTRO DE MEDIANA (15 lecturas)
int medirDistancia() {
  const int numLecturas = 3;
  int lecturas[numLecturas];

  // 1. Tomamos las 15 lecturas y las guardamos en el arreglo
  for (int i = 0; i < numLecturas; i++) {
    lecturas[i] = disparoUltrasonico();
    delay(15); 
  }

  // 2. Ordenamos el arreglo de menor a mayor (Método de Inserción)
  for (int i = 1; i < numLecturas; i++) {
    int actual = lecturas[i];
    int j = i - 1;
    
    // Movemos los elementos mayores hacia la derecha
    while (j >= 0 && lecturas[j] > actual) {
      lecturas[j + 1] = lecturas[j];
      j--;
    }
    lecturas[j + 1] = actual;
  }

  // 3. Retornamos la mediana
  // En un arreglo de 15 elementos (índices del 0 al 14), el centro exacto es el índice 7
  return lecturas[1];
}

void loop() {
  int distancia = medirDistancia();
  Serial.print("\t| Distancia: "); Serial.print(distancia);
  Serial.println(" cm");

  // ==========================================================
  // SUPERVIVENCIA: LECTURA DE BORDES (PRIORIDAD ABSOLUTA)
  // ==========================================================
  bool bordeIzq = detectarBlanco(InfraIzq, negroIzq);
  bool bordeDer = detectarBlanco(InfraDer, negroDer);
  bool bordeAtras = detectarBlanco(InfraAtras, negroAtras);

  if (bordeIzq || bordeDer) {
    regresarAlCentro(1); // Detectó orilla por delante
    return; // Corta este ciclo del loop para volver a escanear desde cero
  } else if (bordeAtras) {
    regresarAlCentro(2); // Detectó orilla por detrás
    return; // Corta este ciclo del loop
  }

  if (distancia > 0 && distancia <= DISTANCIA_ATAQUE) {
    // --- OPONENTE DETECTADO ---
        
    // Si es la primera vez que lo ve, frena en seco para matar inercia
    if (!objetivoPrevio) {
      detener();
      delay(60); 
    }

    int confDistancia = medirDistancia();
        
    if (confDistancia > 0 && confDistancia <= DISTANCIA_ATAQUE) {
      avanzar(velocidad); // Ataque final
      velocidadGiroAct = maxVelocidadGiro;
    } 
        
    objetivoPrevio = true; 
    // Restauramos la velocidad de giro original porque ya lo encontramos
    return;
        
  } else {
    // --- NO HAY NADIE A LA VISTA ---
        
    // Si lo teníamos en la mira y lo acabamos de perder (SE PASÓ)
    if (objetivoPrevio) {
      direccionBusqueda = -direccionBusqueda; // Invierte dirección
          
      // APLICAMOS LA AMORTIGUACIÓN MATEMÁTICA (El "Freno")
      velocidadGiroAct = velocidadGiroAct * factorAmortiguacion;
      Serial.println(" velocidad");
      Serial.println(velocidadGiroAct);
          
      // Evitamos que la velocidad baje tanto que los motores no giren
      if (velocidadGiroAct < minVelocidadGiro) {
        velocidadGiroAct = minVelocidadGiro;
      }
          
      objetivoPrevio = false; 
    }

    // BÚSQUEDA POR PASOS AMORTIGUADA
    if (direccionBusqueda == 1) {
      girarDerecha(velocidadGiroAct); 
    } else {
      girarIzquierda(velocidadGiroAct); 
    }
  }
}

void girarDerecha(int velocidadApli) {
  digitalWrite(MotorIzqAtras, LOW);
  analogWrite(MotorIzqAdelante, velocidadApli); 
  
  digitalWrite(MotorDerAdelante, LOW);
  analogWrite(MotorDerAtras, velocidadApli);
}

void girarIzquierda(int velocidadApli) {
  digitalWrite(MotorDerAtras, LOW);
  analogWrite(MotorDerAdelante, velocidadApli);
  
  digitalWrite(MotorIzqAdelante, LOW);
  analogWrite(MotorIzqAtras, velocidadApli);
}

void detener() {
  digitalWrite(MotorDerAtras, LOW);
  digitalWrite(MotorIzqAtras, LOW);
  digitalWrite(MotorDerAdelante, LOW);
  digitalWrite(MotorIzqAdelante, LOW);
}

void avanzar(int velocidadApli) {
  digitalWrite(MotorDerAtras, LOW);
  digitalWrite(MotorIzqAtras, LOW);
  analogWrite(MotorDerAdelante, velocidadApli); 
  analogWrite(MotorIzqAdelante, velocidadApli);
}

void retroceder(int velocidadApli) {
  digitalWrite(MotorDerAdelante, LOW);
  digitalWrite(MotorIzqAdelante, LOW);
  analogWrite(MotorDerAtras, velocidadApli); 
  analogWrite(MotorIzqAtras, velocidadApli); 
}

// Evalúa si un sensor está viendo la línea blanca
bool detectarBlanco(int pin, int valorRefNegro) {
  return (abs(analogRead(pin) - valorRefNegro) > MARGEN_COLOR);
}

// Rutina para regresar al centro del domo de forma SEGURA (sin ceguera)
void regresarAlCentro(int caso) {
  // Calculamos el tiempo necesario de motor para recorrer el radio del domo
  int tiempoRegreso = radioDomo * tiempoPorCm; 
  int pasos = tiempoRegreso / 10; // Dividimos el tiempo en micro-pausas de 10ms

  if (caso == 1) { 
    // CASO 1: Detectó blanco de frente (Izq o Der)
    retroceder(velocidad);
    delay(300); // Se aleja de la orilla primero (este delay corto es seguro)
    
    girarDerecha(velocidad);
    delay(400); // Gira aprox 180 grados (DEBES AJUSTAR este delay empíricamente)
    
    avanzar(velocidad);
    delay(tiempoRegreso); // Avanza hacia el centro
    } else if (caso == 2) { 
    // CASO 2: Detectó blanco por atrás
    avanzar(velocidad);
    // Escaneo activo hacia el centro
    for (int i = 0; i < pasos; i++) {
      if (detectarBlanco(InfraIzq, negroIzq) || detectarBlanco(InfraDer, negroDer) || detectarBlanco(InfraAtras, negroAtras)) {
        break; // Rompe el avance si se topa con otra orilla
      }
      delay(10);
    }
  }
  
  detener();
  objetivoPrevio = false; // Reiniciamos la lógica de cacería para no girar loco
}