#include "BluetoothSerial.h"
BluetoothSerial SerialBT;

//Pines y Variables de Encoders 
const int encoderA_D = 16; const int encoderB_D = 19;
const int encoderA_I = 4;  const int encoderB_I = 21;
volatile int32_t count_D = 0; volatile int32_t count_I = 0;

//Pines Motores
const int IN1_D = 33; const int IN2_D = 13; const int PWMD = 25;
const int IN1_I = 32; const int IN2_I = 14; const int PWMI = 26;

//Parámetros del Robot 
const float R = 0.0325;//0.038 0.0320
const float L = 0.230;//0.245 
const float D = 0.15;
const int N = 1965;//1968

//Odometría y Retroalimentación 
float x = 0, y = 0, theta = 0;
long cr = 0, cl = 0;
long cr_old = 0, cl_old = 0;
float v_real = 0, w_real = 0; 

// Variables del Controlador 
float v= 0, w= 0; 
float xh = 0, yh = 0;
float kx = 2.5, ky = 2.5; 
float n_gain = 3.0; //ganancia de la red

// Ganancias de Calibración 
float g = 600;
float t_gain = -27; 
float MAX_PWM = 250.0;

//Trayectoria y Tiempo 
float tf = 60.0;
float dt = 0.05;
float current_time = 0.0;
float ax0, ax1, ax2, ax3, ay0, ay1, ay2, ay3;
float xh_d_final = 0.65, yh_d_final = 0.50; 

int opcion = 3; // 1: Polinomio, 2: Circulo, 3: Trebol, 4:lemniscata, 5:splines lineales
float R_traj = 0.66; 
float w_t = 0.502; 
float freq = 0.2;

float A = 0.66;      
float w_ocho = 0.3;

float A_petalos = 0.66;     
float w_petalos = 0.3;

float R_corazon = 1;    
float w_corazon = 0.2;   

float xh_d = 0, yh_d = 0;  
float xhp_d = 0, yhp_d = 0; 

//spline
float td_points[9] = {0.0, 3.7500, 7.5000, 11.2500, 15.0000, 18.7500, 22.5000, 26.2500, 30.0000};

struct Coeffs {
    float a, b, c, d;
};


const int N_POINTS = 9; 
Coeffs Sx_cuadro[N_POINTS - 1] = {
  { 0.0007,  0.0000,  0.1231, 0.0000},
  {-0.0036,  0.0082,  0.1538, 0.5000},
  { 0.0043, -0.0327,  0.0619, 1.0000},
  {-0.0041,  0.0159, -0.0012, 1.0000},
  { 0.0028, -0.0308, -0.0571, 1.0000},
  { 0.0025,  0.0006, -0.1703, 0.5000},
  {-0.0031,  0.0283, -0.0619, 0.0000},
  { 0.0006, -0.0071,  0.0177, 0.0000}
};

Coeffs Sy_cuadro[N_POINTS - 1] = {
  {-0.0006,  0.0000,  0.0088, 0.0000},
  { 0.0031, -0.0071, -0.0177, 0.0000},
  {-0.0025,  0.0283,  0.0619, 0.0000},
  {-0.0028,  0.0006,  0.1703, 0.5000},
  { 0.0041, -0.0308,  0.0571, 1.0000},
  {-0.0043,  0.0159,  0.0012, 1.0000},
  { 0.0036, -0.0327, -0.0619, 1.0000},
  {-0.0007,  0.0082, -0.1538, 0.5000}
};

Coeffs Sx_seno[N_POINTS -1] = {
  {0.0000, 0.0000, 0.0667, 0.0000},
  {0.0000, 0.0000, 0.0667, 0.2500},
  {0.0000, 0.0000, 0.0667, 0.5000},
  {0.0000, 0.0000, 0.0667, 0.7500},
  {0.0000, 0.0000, 0.0667, 1.0000},
  {0.0000, 0.0000, 0.0667, 1.2500},
  {0.0000, 0.0000, 0.0667, 1.5000},
  {0.0000, 0.0000, 0.0667, 1.7500}
};

Coeffs Sy_seno[N_POINTS -1] = {
  {-0.0047,  0.0000,  0.2000,  0.0000},
  { 0.0047, -0.0533,  0.0000,  0.5000},
  { 0.0047,  0.0000, -0.2000,  0.0000},
  {-0.0047,  0.0533,  0.0000, -0.5000},
  {-0.0047,  0.0000,  0.2000,  0.0000},
  { 0.0047, -0.0533,  0.0000,  0.5000},
  { 0.0047, -0.0000, -0.2000,  0.0000},
  {-0.0047,  0.0533,  0.0000, -0.5000}
};

Coeffs* current_Sx = Sx_cuadro; 
Coeffs* current_Sy = Sy_cuadro;

bool ejecutando = false;
unsigned long lastWait = 0;


//Interrupciones
void IRAM_ATTR encoderD_A() { if (digitalRead(encoderA_D) == digitalRead(encoderB_D)) count_D++; else count_D--; }
void IRAM_ATTR encoderD_B() { if (digitalRead(encoderA_D) != digitalRead(encoderB_D)) count_D++; else count_D--; }
void IRAM_ATTR encoderI_A() { if (digitalRead(encoderA_I) == digitalRead(encoderB_I)) count_I++; else count_I--; }
void IRAM_ATTR encoderI_B() { if (digitalRead(encoderA_I) != digitalRead(encoderB_I)) count_I++; else count_I--; }

void setup() {
  delay(5000);
  Serial.begin(115200);
  SerialBT.begin("Zenon_Robot");

  pinMode(encoderA_D, INPUT); pinMode(encoderB_D, INPUT);
  pinMode(encoderA_I, INPUT); pinMode(encoderB_I, INPUT);
  pinMode(IN1_D, OUTPUT); pinMode(IN2_D, OUTPUT); pinMode(PWMD, OUTPUT);
  pinMode(IN1_I, OUTPUT); pinMode(IN2_I, OUTPUT); pinMode(PWMI, OUTPUT);

  attachInterrupt(digitalPinToInterrupt(encoderA_D), encoderD_A, CHANGE);
  attachInterrupt(digitalPinToInterrupt(encoderB_D), encoderD_B, CHANGE);
  attachInterrupt(digitalPinToInterrupt(encoderA_I), encoderI_A, CHANGE);
  attachInterrupt(digitalPinToInterrupt(encoderB_I), encoderI_B, CHANGE);

  calculos_punto();
  current_Sx = Sx_cuadro;
  current_Sy = Sy_cuadro;
}

void loop() {
  if (SerialBT.available()) {
    String msg = SerialBT.readStringUntil('\n');
    procesarComando(msg);
  }//conectar con la interfaz

  if (ejecutando) {
    if (current_time <= tf) {
      odometria();

      // PASO 1: Punto de interés 
      xh = x + D * cos(theta);
      yh = y + D * sin(theta);

      // Trayectoria Deseada 
      float xd, xdp, xdpp, yd, ydp, ydpp;
      float xd_temp, xdp_temp, xdpp_temp;
      float yd_temp, ydp_temp, ydpp_temp;
      float tt = current_time;
      switch (opcion) {
        case 1:{ // Polinomio Cúbico 
          xd = (ax3 * pow(tt, 3)) + (ax2 * pow(tt, 2)) + (ax1 * tt) + ax0;
          xdp = (3.0 * ax3 * pow(tt, 2)) + (2.0 * ax2 * tt) + ax1;
          xdpp = (6.0 * ax3 * tt) + (2.0 * ax2);
          yd = (ay3 * pow(tt, 3)) + (ay2 * pow(tt, 2)) + (ay1 * tt) + ay0;
          ydp = (3.0 * ay3 * pow(tt, 2)) + (2.0 * ay2 * tt) + ay1;
          ydpp = (6.0 * ay3 * tt) + (2.0 * ay2);
          break;
        }

        case 2:{ // Círculo Tangente 
          xd = R_traj * (1.0 - cos(w_t * tt));
          yd = R_traj * sin(w_t * tt);
          xdp = R_traj * w_t * sin(w_t * tt);
          ydp = R_traj * w_t * cos(w_t * tt);
          xdpp = R_traj * pow(w_t, 2) * cos(w_t * tt);
          ydpp = -R_traj * pow(w_t, 2) * sin(w_t * tt);
          break;
        }

        case 3:{ //infinito
          float th = w_ocho * tt;
          xd = A * sin(th);
          yd = A * sin(th) * cos(th); 
          xdp = A * w_ocho * cos(th);
          ydp = A * w_ocho * (cos(th)*cos(th) - sin(th)*sin(th)); 
          xdpp = -A * w_ocho * w_ocho * sin(th);
          ydpp = -2.0 * A * w_ocho * w_ocho * sin(2 * th);      
          break;
        } 

        case 4: { // Cuatrifolia
          float th = w_petalos * tt;
          float r = A_petalos * sin(2 * th); 
          xd = r * cos(th);
          yd = r * sin(th);
          xdp = A_petalos * w_petalos * (2 * cos(2*th) * cos(th) - sin(2*th) * sin(th));
          ydp = A_petalos * w_petalos * (2 * cos(2*th) * sin(th) + sin(2*th) * cos(th));
          xdpp = -5 * A_petalos * w_petalos * w_petalos * sin(2*th) * cos(th); 
          ydpp = -5 * A_petalos * w_petalos * w_petalos * sin(2*th) * sin(th);
          break;
        }

        case 5:{
          float th = w_corazon * tt;
          float x_base = 16 * pow(sin(th), 3);
          float y_base = 13 * cos(th) - 5 * cos(2 * th) - 2 * cos(3 * th) - cos(4 * th);

          float scale = R_corazon / 30.0;
          xd = scale * x_base;
          yd = scale * y_base;
          xdp = scale * 48 * pow(sin(th), 2) * cos(th) * w_corazon;
          ydp = scale * ( -13 * sin(th) + 10 * sin(2 * th) + 6 * sin(3 * th) + 4 * sin(4 * th) ) * w_corazon;
          xdpp = scale * 48 * w_corazon * w_corazon * (2 * sin(th) * pow(cos(th), 2) - pow(sin(th), 3));
          ydpp = scale * (-13 * cos(th) + 20 * cos(2 * th) + 18 * cos(3 * th) + 16 * cos(4 * th) ) * w_corazon * w_corazon;
          break;
        }

        case 6:{
          Evaluar_Splines(current_Sx, td_points, current_time, &xd_temp, &xdp_temp, &xdpp_temp);
          Evaluar_Splines(current_Sy, td_points, current_time, &yd_temp, &ydp_temp, &ydpp_temp);
          xd = xd_temp;
          yd = yd_temp;
          xdp = xdp_temp;
          ydp = ydp_temp;
          xdpp = xdpp_temp;
          ydpp = ydpp_temp;
        }

      }

      //Control cinemático para obtener velocidades deseadas
      float ux = xdp + kx * (xd - xh);
      float uy = ydp + ky * (yd - yh);

      //Error de velocidad 
      float ex = (cos(theta) * v_real - D * sin(theta) * w_real) - ux;
      float ey = (sin(theta) * v_real + D * cos(theta) * w_real) - uy; 
      

      //La red
      float zha_x = xdpp - (-sin(theta) * w_real * v_real - D * cos(theta) * pow(w_real, 2)) - (n_gain * ex);
      float zha_y = ydpp - (- D * cos(theta) * w_real * v_real - D * sin(theta) * pow(w_real, 2)) - (n_gain * ey);

      //Aceleracion
      float dv = cos(theta) * zha_x + sin(theta) * zha_y;
      float dw = (-1.0 / D) * sin(theta) * zha_x + (1.0 / D) * cos(theta) * zha_y;

      //Convertir aceleraciones a velocidades
      v += dv * dt;
      w += dw * dt;

      //Pwm de los motores
      float wd = (g - t_gain) * (v + w * L); 
      float wi = (g + t_gain) * (v - w * L); 

      wd = constrain(wd, -MAX_PWM, MAX_PWM);
      wi = constrain(wi, -MAX_PWM, MAX_PWM);

      mover_Motores_Valores(wd, wi);

      // envio de datos a la interfaz
      SerialBT.printf("%.4f,%.4f,%.4f,%.4f,%.4f\n", current_time, xh, yh, xd, yd);

      //paso de integracion
      current_time += dt;
      delay(50); 
      
    } else {
      apagar_Motores();
      ejecutando = false;
      v = 0; w = 0;
      SerialBT.println("FIN");
    }
  } else {
    // confirmar conexion
    if (millis() - lastWait > 1000) {
      SerialBT.println("WAIT");
      lastWait = millis();
    }
    apagar_Motores();
  }
}

void procesarComando(String msg) {
  int c1 = msg.indexOf(','), c2 = msg.indexOf(',', c1 + 1), c3 = msg.indexOf(',', c2 + 1);
  opcion = msg.substring(0, c1).toInt();
  float d1 = msg.substring(c1 + 1, c2).toFloat();
  float d2 = msg.substring(c2 + 1, c3).toFloat(); 
  tf = msg.substring(c3 + 1).toFloat();

  x = 0; y = 0; theta = 0; count_D = 0; count_I = 0; cr_old = 0; cl_old = 0;
  current_time = 0; v = 0; w = 0;
  
  if (opcion == 1) { 
    xh_d_final = d1; yh_d_final = d2; 
    calculos_punto(); 
  } else if (opcion == 2) { 
    R_traj = d1; 
    w_t = d2; 
  } else if (opcion == 3) { 
    A = d1; 
    w_ocho = d2; 
  } else if (opcion == 4) {
    A_petalos = d1;
    w_petalos = d2;
  }else if(opcion == 5){
    R_corazon = d1;      
    w_corazon = d2;
  }else if(opcion == 6){
    if(d1 == 1.0){
      current_Sx = Sx_cuadro;
      current_Sy = Sy_cuadro;
    }else if(d1 == 2.0){
      current_Sx = Sx_seno;
      current_Sy = Sy_seno;
    }
    tf = 30;
  }
  ejecutando = true;
}

void odometria() {
  cr = count_D; cl = count_I;
  float d_cr = (float)(cr - cr_old);
  float d_cl = (float)(cl - cl_old);
  cr_old = cr; cl_old = cl;

  float wr_rad = (d_cr / (float)N) * (2.0 * PI / dt);
  float wl_rad = (d_cl / (float)N) * (2.0 * PI / dt);

  v_real = (R / 2.0) * (wr_rad + wl_rad);
  w_real = (R / L) * (wr_rad - wl_rad); 

  float delta_d = v_real * dt;
  float delta_theta = w_real * dt;

  x += delta_d * cos(theta);
  y += delta_d * sin(theta);
  theta += delta_theta;
  theta = atan2(sin(theta), cos(theta));
}

void calculos_punto() {
  ax0 = 0; ax1 = 0;
  ax2 = -((3.0 * 0) / (tf * tf)) + ((3.0 * xh_d_final) / (tf * tf));
  ax3 = ((2.0 * 0) / (tf * tf * tf)) - ((2.0 * xh_d_final) / (tf * tf * tf));
  ay0 = 0; ay1 = 0;
  ay2 = -((3.0 * 0) / (tf * tf)) + ((3.0 * yh_d_final) / (tf * tf));
  ay3 = ((2.0 * 0) / (tf * tf * tf)) - ((2.0 * yh_d_final) / (tf * tf * tf));
}

void Evaluar_Splines(const Coeffs s_array[], const float t_array[], float time, float* qk, float* qpk, float* qppk) {
    int n = N_POINTS;
    int k = 0;

    if (time >= t_array[n - 1]) {
        k = n - 2; 
    } else if (time <= t_array[0]) {
        k = 0;
    } else {
        for (int i = 0; i < n - 1; i++) {
            if (time >= t_array[i] && time <= t_array[i + 1]) {
                k = i;
                break;
            }
        }
    }

    float tau = time - t_array[k];

    float a = s_array[k].a;
    float b = s_array[k].b;
    float c = s_array[k].c;
    float d = s_array[k].d;
    *qk = a*pow(tau, 3) + b*pow(tau, 2) + c*tau + d;
    
    *qpk = 3.0*a*pow(tau, 2) + 2.0*b*tau + c;
    
    *qppk = 6.0*a*tau + 2.0*b;
}

void mover_Motores_Valores(float wd, float wi) {
  int min_pwm = 70; 
  if (wd != 0) {
    int pwm_d = (int)abs(wd) + min_pwm; 
    if (pwm_d > 255) pwm_d = 255;
    if (wd > 0) { digitalWrite(IN1_D, HIGH); digitalWrite(IN2_D, LOW); }
    else { digitalWrite(IN1_D, LOW); digitalWrite(IN2_D, HIGH); }
    analogWrite(PWMD, pwm_d);
  } else { analogWrite(PWMD, 0); }

  if (wi != 0) {
    int pwm_i = (int)abs(wi) + min_pwm;
    if (pwm_i > 255) pwm_i = 255;
    if (wi > 0) { digitalWrite(IN1_I, HIGH); digitalWrite(IN2_I, LOW); }
    else { digitalWrite(IN1_I, LOW); digitalWrite(IN2_I, HIGH); }
    analogWrite(PWMI, pwm_i);
  } else { analogWrite(PWMI, 0); }
}

void apagar_Motores() {
  analogWrite(PWMD, 0); analogWrite(PWMI, 0);
  digitalWrite(IN1_D, LOW); digitalWrite(IN2_D, LOW);
  digitalWrite(IN1_I, LOW); digitalWrite(IN2_I, LOW);
}