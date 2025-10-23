#include <30F4011.h>
#DEVICE ADC=10
#FUSES NOWDT, FRC_PLL16, PR, NOCKSFSM, WPSB16, WPSA512, PUT64, NOBROWNOUT, BORRES
#FUSES LPOL_HIGH, HPOL_HIGH, NOPWMPIN, MCLR, NOPROTECT, NOWRT, NODEBUG
#use delay(clock=117920000)
//#use rs232(UART2,baud=9600,parity=N,bits=8)
#include <stdlib.h>
#include <stdio.h>

// --- Definiciones ---
#define LOW   0
#define HIGH  1

#define pinGO       PIN_E8
#define pinREADY    PIN_C14
#define led         PIN_C15
#define S0          PIN_B8
#define S1          PIN_B7
#define S2          PIN_B6
#define S3          PIN_B5

// Pines del multiplexor (en CCS se usan las macros PIN_Xn directamente)
int16 selectPins[4] = {PIN_B8, PIN_B7, PIN_B6, PIN_B5};

// Sensores
#define umbral       850
#define numSensores  14
int16 valoresAnalogicos[numSensores];
int8  valoresDigitales[numSensores];

// Pines motores
#define dirDer  PIN_F0
#define dirIzq  PIN_F1

// Control PD
float Kp = 1500.0;//1500//1200 ultimo
float Kd = 2500.0;//2500
float errorPrevio = 0;
float derivadaFiltrada = 0;
float salida = 0;
float alpha = 1.0;

// Velocidades
int16 velocidadBase = 8000;//5000
int16 velocidadMax  = 8100;//5500

// Estados
enum EstadoRobot { APAGADO, LISTO, EN_MARCHA };
enum EstadoRobot estado = APAGADO;
int8 estadoGOAnterior = LOW;

// --- Funci�n tipo Arduino constrain ---
int16 constrain_ccs(int16 x, int16 a, int16 b) {
   if (x < a) return a;
   if (x > b) return b;
   return x;
}

// Multiplexor
void setMultiplexor(int8 channel) {
   int i;
   for (i = 0; i < 4; i++) {
      output_bit(selectPins[i], (channel >> i) & 1);
   }
}

// Lectura de sensores
void leerSensores() {
   int i;
   for (i = 0; i < numSensores; i++) {
      setMultiplexor(i);
      delay_us(3);
      valoresAnalogicos[i] = read_adc();
      valoresDigitales[i] = (valoresAnalogicos[i] > umbral) ? 1 : 0;
   }
}

// Calcular error
int calcularError(float *errorOut) {
   int32 sumaPesos = 0;
   int16 sumaLecturas = 0;
   int i;

   for (i = 0; i < numSensores; i++) {
      int lectura = valoresDigitales[i];
      sumaPesos += lectura * (i * 100);
      sumaLecturas += lectura;
   }

   if (sumaLecturas == 0) return 0;

   float posicionProm = (float)sumaPesos / (float)sumaLecturas;
   *errorOut = posicionProm - ((numSensores - 1) * 100 / 2.0);
   return 1;
}

// Control de motores
void controlMotores(float salida) {
   int16 velIzq = velocidadBase + salida;
   int16 velDer = velocidadBase - salida;

   int1 dirIzqFwd = 1;
   int1 dirDerFwd = 1;

   if (velIzq < 0) {
      velIzq = -velIzq;
      dirIzqFwd = 0;
   }
   if (velDer < 0) {
      velDer = -velDer;
      dirDerFwd = 0;
   }

   velIzq = constrain_ccs(velIzq, 0, velocidadMax);
   velDer = constrain_ccs(velDer, 0, velocidadMax);

   output_bit(dirIzq, dirIzqFwd ? HIGH : LOW);
   output_bit(dirDer, dirDerFwd ? LOW : HIGH);

   set_pwm_duty(4, velIzq);
   set_pwm_duty(3, velDer);
}

void detenerRobot() {
   set_pwm_duty(4, 0);
   set_pwm_duty(3, 0);
}

// --- MAIN ---
void main() {
   int16 Vel_turbina  = 1950;// Max 1950 Min 919
   setup_compare(3, COMPARE_PWM | COMPARE_TIMER2);
   setup_compare(4, COMPARE_PWM | COMPARE_TIMER3);
   setup_timer3(TMR_INTERNAL | TMR_DIV_BY_1, 19654);
   setup_timer2(TMR_INTERNAL | TMR_DIV_BY_1, 19654);
   detenerRobot();
   delay_ms(1000);
   set_pwm_duty(3, 0);
   set_pwm_duty(4, 0);
   // ADC
   setup_adc_ports(sAN4);
   setup_adc(ADC_CLOCK_INTERNAL);
   set_adc_channel(4);
   setup_motor_pwm(1,MPWM_FREE_RUN,64,1,4068); //setup four PWM generators con (4,MPWM_FREE_RUN,64,1,9000)=150Hz
   set_motor_unit(1,1,MPWM_INDEPENDENT | MPWM_ENABLE_H | MPWM_FAULT_NO_CHANGE,0,0); //Now set each output pair to use different generator
   set_motor_pwm_duty(1,1,919); //se configura a la minima velocidad la turbina
   delay_ms(4000);               //durante 4s

   while (TRUE) {
      int estadoREADY = input(pinREADY);
      int estadoGO = input(pinGO);
      int bandera=0; 
      // Estados
      if (estadoREADY == HIGH) {
         estado = LISTO;
      } else if (estadoGO == HIGH && estado == LISTO) {
         estado = EN_MARCHA;
         output_low(led);
      }

      if (estado == EN_MARCHA && estadoGOAnterior == HIGH && estadoGO == LOW) {
         estado = APAGADO;
         bandera=1;
      }

      estadoGOAnterior = estadoGO;

      switch (estado) {
         case APAGADO:
         if (bandera==1) {
             output_bit(dirIzq, LOW);
             output_bit(dirDer,HIGH);
             set_pwm_duty(4, 5000);
             set_pwm_duty(3, 5000);
             delay_ms(70);
             set_motor_pwm_duty(1,1,919);
             bandera=0;}
               detenerRobot();
               output_low(led);
            break;

         case LISTO:
            detenerRobot();
            output_toggle(led);
            set_motor_pwm_duty(1,1,Vel_turbina);
            delay_ms(500);
            break;

         case EN_MARCHA: {
            float nuevoError;
            int lineaDetectada;
              bandera=1;
            output_high(led);
            leerSensores();
            lineaDetectada = calcularError(&nuevoError);
            //printf("error = %f \n\r",nuevoError);
            if (lineaDetectada) {
               float derivadaCruda = nuevoError - errorPrevio;
               derivadaFiltrada = alpha * derivadaCruda + (1 - alpha) * derivadaFiltrada;
               errorPrevio = nuevoError;
               salida = (Kp * errorPrevio + Kd * derivadaFiltrada) / 100.0;
            } else {
               salida = (Kp * errorPrevio + Kd * derivadaFiltrada) / 100.0;
            }
           controlMotores(salida);
            //detenerRobot();
           // printf("salida = %f \n\r",salida);
         }
         break;
      }
     delay_ms(20);
   }
}
