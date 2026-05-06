#include <string.h>
#include <stdbool.h>
#include <stdlib.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/uart.h"
#include "driver/gpio.h"
#include "stdio.h"
#include "driver/ledc.h"
#include "driver/timer.h"
#include "esp_timer.h"
#include "esp_adc/adc_oneshot.h"

// Salidas control motor
    // Bobinas
    #define Amas 19
    #define Amenos 18
    #define Bmas 5
    #define Bmenos 17
    // Enable
    #define AEN 16
    #define BEN 4

// Salida Elemento calefactor
#define Calefactor 22

// Salida Elemento iluminador
#define led 25 // Este es el PWM, la salida realmente se definió abajo

// Entradas de Sensores
#define Temp 15
#define Luz 2

// UART
#define UART_PORT UART_NUM_0

//ADC
#define SAMPLE_PERIOD_US 5000
int adc_temp = 0;
int adc_luz = 0;
float T_medida = 0;
float L_medida = 0;

// PWM
int duty = 0;



//Variables
static int step = 0;
static int direction = 0;
int velocidad = 1;
bool apagar = 0;
bool motor_on = 0;

uint8_t T_control = 25;

int pasos[8][4] = {
    {1,0,0,0},
    {1,0,1,0},
    {0,0,1,0},
    {0,1,1,0},
    {0,1,0,0},
    {0,1,0,1},
    {0,0,0,1},
    {1,0,0,1}
};

int pines[4] = {Amas, Amenos, Bmas, Bmenos};

void mover(int paso, int direccion) {
    int idx = (direccion == 1) ? paso : (7 - paso); // Esto es un If pero recomprimido :)
    gpio_set_level(AEN,1);
    gpio_set_level(BEN,1);
    gpio_set_level(Amas,   pasos[idx][0]);
    gpio_set_level(Amenos, pasos[idx][1]);
    gpio_set_level(Bmas,   pasos[idx][2]);
    gpio_set_level(Bmenos, pasos[idx][3]);
}

// Interrupción para velocidad (100 pasos/s 0 300 pasos/s)
static bool IRAM_ATTR velocity(void *arg){
    mover(step, direction);
    step = (step + 1) % 8;
    return true;
}


int velocidad_a_steps(int velocidad) {
    if (velocidad == 1) {
        return 100;
    } else if (velocidad == 0) {
        return 300;
    } else {
        return 600;
    }
}

void set_motor(int steps_s) {
    int alarma = 1000000 / (steps_s*2);

    timer_pause(TIMER_GROUP_0, TIMER_0);
    timer_set_counter_value(TIMER_GROUP_0, TIMER_0, 0);
    timer_set_alarm_value(TIMER_GROUP_0, TIMER_0, alarma);
    timer_start(TIMER_GROUP_0, TIMER_0);
}

void rampa_motor(int steps_final) {
    gpio_set_level(AEN, 1);
    gpio_set_level(BEN, 1);

    mover(0, direction);
    vTaskDelay(pdMS_TO_TICKS(200));

    if (steps_final == 100) {
        set_motor(300);
    vTaskDelay(pdMS_TO_TICKS(250));

    // Baja progresivamente hasta la velocidad exigida
    set_motor(250);
    vTaskDelay(pdMS_TO_TICKS(250));

    set_motor(200);
    vTaskDelay(pdMS_TO_TICKS(250));

    set_motor(150);
    vTaskDelay(pdMS_TO_TICKS(250));

    set_motor(100);
    } 
    else if (steps_final == 300) {
        set_motor(50);
        vTaskDelay(pdMS_TO_TICKS(250));
        set_motor(100);
        vTaskDelay(pdMS_TO_TICKS(250));
        set_motor(150);
        vTaskDelay(pdMS_TO_TICKS(250));
        set_motor(200);
        vTaskDelay(pdMS_TO_TICKS(250));
        set_motor(250);
        vTaskDelay(pdMS_TO_TICKS(250));
        set_motor(300);

    } 
    else if (steps_final == 600) {
        set_motor(100);
        vTaskDelay(pdMS_TO_TICKS(250));
        set_motor(200);
        vTaskDelay(pdMS_TO_TICKS(250));
        set_motor(300);
        vTaskDelay(pdMS_TO_TICKS(250));
        set_motor(400);
        vTaskDelay(pdMS_TO_TICKS(250));
        set_motor(500);
        vTaskDelay(pdMS_TO_TICKS(250));
        set_motor(600);

    }
}

void app_main() {

    /////// SALIDAS ///////
    gpio_config_t salidas = {
        .pin_bit_mask = (
            (1ULL << Amas) |
            (1ULL << Amenos) |
            (1ULL << Bmas) |
            (1ULL << Bmenos) |
            (1ULL << AEN) |
            (1ULL << BEN) |
            (1ULL << Calefactor) |
            (1ULL << led) 
        ),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE
    }; gpio_config(&salidas);


    // Timer para baja velocidad
    timer_config_t timer_velocity = {
        .divider = 80,
        .counter_dir = TIMER_COUNT_UP,
        .counter_en = TIMER_PAUSE,
        .alarm_en = TIMER_ALARM_EN,
        .auto_reload = true // flanco de bajada
    };

    timer_init(TIMER_GROUP_0, TIMER_0, &timer_velocity);
    timer_set_counter_value(TIMER_GROUP_0,TIMER_0,0);
    timer_set_alarm_value(
        TIMER_GROUP_0, 
        TIMER_0, 
        1000000
    );
    timer_isr_callback_add(
        TIMER_GROUP_0, 
        TIMER_0, 
        velocity,
        NULL,
        0
    );
    timer_enable_intr(TIMER_GROUP_0, TIMER_0);
    timer_set_counter_value(TIMER_GROUP_0,TIMER_0,0);
    timer_pause(TIMER_GROUP_0, TIMER_0);


    // UART configuration
    uart_config_t uart_config = {
        .baud_rate = 9600,
        .data_bits = UART_DATA_8_BITS,
        .parity =   UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT
    };
    uart_param_config(UART_PORT, &uart_config);
    uart_driver_install(UART_PORT,1024,1024,0,NULL,0);

        // Mensaje de inicio que sale en consola
        char *mensaje_inicio = "\nCONTROL DE TEMPERATURA E ILUMINACIÓN\n"; //con el puntero le estoy indicando que se guarde en la memoria
        uart_write_bytes(UART_PORT,mensaje_inicio,strlen(mensaje_inicio)); // es lo que voy a mandarle al UART0, el strlen me calgula de una cuantod datos voy a mandra al UART
        
        char *mensaje_de_temp = "\nIngrese por favor la temperatura deseada en cualquier momento con el comando SET_TEMP: XXX\n"; //con el puntero le estoy indicando que se guarde en la memoria
        uart_write_bytes(UART_PORT,mensaje_de_temp,strlen(mensaje_de_temp)); // es lo que voy a mandarle al UART0, el strlen me calgula de una cuantod datos voy a mandra al UART
        
        uint8_t data[20];
        static char buffer[20];
        static int index = 0;


    // TImer para los ADC
    timer_config_t timer_pro= {
        .divider = 80,
        .counter_dir = TIMER_COUNT_UP,
        .counter_en = TIMER_PAUSE,
        .alarm_en = TIMER_ALARM_DIS,
        .auto_reload = false,
    };

    timer_init(TIMER_GROUP_1, TIMER_0, &timer_pro);
    timer_set_counter_value(TIMER_GROUP_1,TIMER_0,0);
    timer_start(TIMER_GROUP_1, TIMER_0);
    uint64_t timer_value = 0;


    // ADC para el termistor y el LM35
    adc_oneshot_unit_handle_t adc1_handle; /* Handle */ 
    adc_oneshot_unit_init_cfg_t init_config = {
        .unit_id = ADC_UNIT_2,
    };
    adc_oneshot_new_unit(&init_config, &adc1_handle);


    // Canal con 12 dB (0-3.3)V termistor
    adc_oneshot_chan_cfg_t config_temp = {
        .atten = ADC_ATTEN_DB_12,  // hasta ~3.3V
        .bitwidth = ADC_BITWIDTH_DEFAULT,
    };
    adc_oneshot_config_channel(adc1_handle, ADC_CHANNEL_3, &config_temp);

    // Canal con 12 dB (0-3.3)V fotoresistor
    adc_oneshot_chan_cfg_t config_luz = {
        .atten = ADC_ATTEN_DB_12,  // hasta ~3.3V
        .bitwidth = ADC_BITWIDTH_DEFAULT,
    };
    adc_oneshot_config_channel(adc1_handle, ADC_CHANNEL_2, &config_luz);


    //PWM
    ledc_timer_config_t ledc_timer = {
    .speed_mode       = LEDC_LOW_SPEED_MODE,
    .timer_num        = LEDC_TIMER_0,
    .duty_resolution  = LEDC_TIMER_12_BIT,
    .freq_hz          = 5000,
    .clk_cfg          = LEDC_AUTO_CLK,
    };
    ledc_timer_config(&ledc_timer);

    ledc_channel_config_t ledc_channel = {

        .speed_mode = LEDC_LOW_SPEED_MODE,
        .channel    = LEDC_CHANNEL_0,
        .timer_sel  = LEDC_TIMER_0,
        .intr_type  = LEDC_INTR_DISABLE,
        .gpio_num   = led,
        .duty       = 0, // Duty inicial
        .hpoint     = 0, // Punto de inicio del pulso: 0 (normal)
    };
    ledc_channel_config(&ledc_channel);

    // CONDICIONES INICIALES
    gpio_set_level(AEN,0);
    gpio_set_level(BEN,0);
    gpio_set_level(Amas,0);
    gpio_set_level(Amenos,0);
    gpio_set_level(Bmas,0);
    gpio_set_level(Bmenos,0);
    gpio_set_level(Calefactor,0);

    while (1){

        // LECTURA DEL ADC 
            timer_get_counter_value(TIMER_GROUP_1, TIMER_0, &timer_value);
            if (timer_value >= SAMPLE_PERIOD_US) {
                adc_oneshot_read(adc1_handle, ADC_CHANNEL_3, &adc_temp);
                T_medida = adc_temp/9.5;  // Rango de (0 a 150)°C

                adc_oneshot_read(adc1_handle, ADC_CHANNEL_2, &adc_luz);
                L_medida = (adc_luz * 100.0) / 4095.0;  //Rango de (0 a 100)%

                timer_set_counter_value(TIMER_GROUP_1, TIMER_0, 0);  //Reinicio del timer
            }

        // LEER Y MOSTRAR DATOS CON UART
        int len = uart_read_bytes(UART_PORT, data, sizeof(data)-1, pdMS_TO_TICKS(50));
        if (len > 0) {
            for (int i = 0; i < len; i++) {
                if (data[i] == '\n') {   // ENTER
                    buffer[index] = '\0';   // cerrar string
                    int temp = atoi(buffer);
                    if (temp >= 0 && temp <= 100) {
                        T_control = temp;
                    }
                    index = 0; // reset
                } else {
                    buffer[index++] = data[i];
                }
            }
        }

        // MOSTRAR COSAS UWU
                static int contador = 0;
                contador++;

                if (contador >= 10) {
                    char msg[100];
                    sprintf(msg, "Temp control: %d | Temp: %.2f | Luz: %.2f\n",
                            T_control, T_medida, L_medida);

                    uart_write_bytes(UART_PORT, msg, strlen(msg));
                    contador = 0;
                }



        // Comparaciones
            // SISTEMA DE CALEFACCIÓN
            if(T_medida >= (T_control-1) && T_medida <= (T_control+1)){
                gpio_set_level(Calefactor,1);
                apagar = 1;
            } else if (T_medida < (T_control-1)){
                gpio_set_level(Calefactor,0);
                apagar = 0;
                velocidad = 1; // Baja velocida
                direction = 1; // Horario
            } else if (T_medida<(T_control+3) && T_medida>(T_control+1)){
                gpio_set_level(Calefactor,1);
                apagar = 0;
                velocidad = 1; // Baja velocidad
                direction = 0; // Antihorario
            } else if (T_medida>=(T_control+3) && T_medida<=(T_control+5)){
                gpio_set_level(Calefactor,1);
                apagar = 0;
                velocidad = 0; // Media velocidad
                direction = 0; //Antihorario
            } else {
                gpio_set_level(Calefactor,1);
                apagar = 0;
                velocidad = 2; // Alta velocidad
                direction = 0; // Antihorario
            }


            //SISTEMA DE ILUMINACIÓN
            if (L_medida <= 20){
                duty = 4095-100*4095/100;
            } else if (L_medida>20 && L_medida <= 30 ){
                duty = 4095-80*4095/100;
            } else if (L_medida>30 && L_medida <= 40 ){
                duty = 4095-60*4095/100;
            } else if (L_medida>40 && L_medida <= 60 ){
                duty = 4095-50*4095/100;
            } else if (L_medida>60 && L_medida <= 80 ){
                duty = 4095-30*4095/100;
            } else {
                duty = 4095;
            }

        // FUNCIONES PARA APAGAR EL MOTOR Y CAMBIAR DE VELOCIDAD
        static int velocidad_anterior = -1;
        if (apagar == 1){ 
            if (motor_on == 1){
                step = 0;
                timer_pause(TIMER_GROUP_0, TIMER_0);
                timer_set_counter_value(TIMER_GROUP_0, TIMER_0, 0);

                gpio_set_level(AEN,0);
                gpio_set_level(BEN,0);
                gpio_set_level(Amas,0);
                gpio_set_level(Amenos,0);
                gpio_set_level(Bmas,0);
                gpio_set_level(Bmenos,0);

                motor_on = 0;
                velocidad_anterior = -1;
            }
        } else {
            if (motor_on == 0){ 
                int steps_final = velocidad_a_steps(velocidad);
                rampa_motor(steps_final);

                motor_on = 1;
                velocidad_anterior = velocidad;
            }
            else if (velocidad != velocidad_anterior) {
                int steps_final = velocidad_a_steps(velocidad);
                rampa_motor(steps_final);

                velocidad_anterior = velocidad;
            }
        }
        //Asignar valor de PWM al led
            ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, duty);
            ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0);
        
        vTaskDelay(pdMS_TO_TICKS(50));
    }
}

