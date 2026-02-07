#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_timer.h"
#include "driver/gpio.h"
#include "driver/uart.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "driver/ledc.h"

#include <math.h>
#include "driver/ledc.h"

#define MOTOR_PWM_TIMER LEDC_TIMER_1
#define MOTOR_PWM_BIT_NUM LEDC_TIMER_10_BIT

#define RIGHT_PWM_PIN GPIO_NUM_19
#define LEFT_PWM_PIN GPIO_NUM_21


#define UART_PORT_NUM UART_NUM_0 //uart port no. 0
#define BAUD_RATE 115200
#define BUF_SIZE 512
#define UART_TXD 1 //pin 43
#define UART_RXD 3 //pin 44
#define NUM_SWITCHES 5
#define NUM_MOTORS 3

#define CONFIG_LOG_MAXIMUM_LEVEL 3

int motor_pins [7] = {
        GPIO_NUM_21,GPIO_NUM_19, //L
        GPIO_NUM_32,GPIO_NUM_33, //C
        GPIO_NUM_25,GPIO_NUM_26 //R
};


typedef enum {
    Start = 0,
    Trig = 1,
    Left_Close = 2,
    Left_Open = 3,
    Right_Close = 4,
    Right_Open = 5,
    Center_Close = 6,
    Center_Open = 7,
    E_Stop = 8,
} State_type;
State_type state = Start;


TaskHandle_t handles[3];
int switch_pins[NUM_SWITCHES + 1] = {12,13,14,4,27}; //L, C, R, Inner, Footpedal
int motor_states[4] = {0,0,0}; //-1 for backwards drive, 1 for forewards drive, 0 for no drive

int stall_timeout = 5000; //ms

char status[20] = "status message";

static const char *TAG = "shirt-folder";


void motor_driver(void * params){

    ESP_LOGI(TAG, "motor_driver init");
     //L, C, R motor pins (AB, AB, AB)
    int motor_states_prior[4] = {0,0,0}; //detecting when motor states change from 0 to -1 or 1 to allow for timing from stall detection.
    long long drive_times[4] = {0,0,0}; //reset to zero when motor is not driving in a particular direction. Set to millis timecode when motor begins driving.

    ESP_LOGI(TAG, "setting pin direction");

    ledc_channel_config_t channels [NUM_MOTORS*2] = {0};
    ledc_timer_config_t timer= {0};
    timer.speed_mode = LEDC_HIGH_SPEED_MODE;
    timer.duty_resolution = 10;
    timer.timer_num = MOTOR_PWM_TIMER;
    timer.freq_hz = 25000;

    for(int i = 0; i < NUM_MOTORS*2;i++){
        ESP_LOGI(TAG, "loop");
        channels[i].gpio_num = motor_pins[i];
        channels[i].speed_mode = LEDC_HIGH_SPEED_MODE;
        channels[i].channel = i; // LEDC_CHANNEL 0 through 5
        channels[i].intr_type = LEDC_INTR_DISABLE;
        channels[i].timer_sel = MOTOR_PWM_TIMER;
        channels[i].duty = 10;
        
        ESP_ERROR_CHECK( ledc_channel_config(&channels[i]) );
        ESP_ERROR_CHECK( ledc_timer_config(&timer) );
    }
    // for(int i = 0; i < 6; i++){
    //     //esp_rom_gpio_pad_select_gpio(motor_pins[i]);
    //     ESP_ERROR_CHECK(gpio_set_direction(motor_pins[i],GPIO_MODE_OUTPUT));
    // }
    
    ESP_LOGI(TAG, "pin direction success");

    //vTaskStartScheduler(); //not sure if necessary

    //Trigger state = E-stop

    while(1){

        //state -> motor-state
        for(int i = 0; i<3;i++) motor_states[i] = 0;

        switch (state){

            case Start:
                break;
            case Left_Close:
                motor_states[0] = 1;
                break;
            case Left_Open:
                motor_states[0] = -1;
                break;
            case Right_Close:
                motor_states[2] = 1;
                break;
            case Right_Open:
                motor_states[2] = -1;
                break;
            case Center_Close:
                motor_states[1] = 1;
                break;
            case Center_Open:
                motor_states[1] = -1;
                break;
            case E_Stop:
                break;
            default:
                state = Start;

        }

        for(int i = 0; i < NUM_MOTORS; i++){
            
            //stall detection
            if (motor_states_prior[i] == 0 && motor_states[i] != 0){
                drive_times[i] = xTaskGetTickCount();
            }
            if (motor_states[i] == 0){
                drive_times[i] = 0;
            }
            if(drive_times[i]&&(xTaskGetTickCount() - drive_times[i])>stall_timeout){ //if drive-times becomes non-zero
                state = E_Stop;
            }

            for(int i = 0; i < 3; i++) motor_states_prior[i] = motor_states[i];

            // if(motor_states[i] == 1){
            //     ESP_ERROR_CHECK(gpio_set_level(motor_pins[2*i],1));
            //     ESP_ERROR_CHECK(gpio_set_level(motor_pins[2*i+1],0));
            // }
            // if(motor_states[i] == -1){
            //     ESP_ERROR_CHECK(gpio_set_level(motor_pins[2*i],0));
            //     ESP_ERROR_CHECK(gpio_set_level(motor_pins[2*i+1],1));
            //     // ESP_ERROR_CHECK(analog_write(motor_pins[2*i+1],1));
            // }
            // if(motor_states[i] == 0){
            //     ESP_ERROR_CHECK(gpio_set_level(motor_pins[2*i],0));
            //     ESP_ERROR_CHECK(gpio_set_level(motor_pins[2*i+1],0));
            // }
            
            float left_duty_fraction = 0.80;
            if(i == 1){
                float left_duty_fraction = 0.10;
            }


            uint32_t max_duty = (1 << MOTOR_PWM_BIT_NUM) - 1;
            uint32_t left_duty = lroundf(left_duty_fraction * (float)max_duty);
    
            if(motor_states[i] == 1){
                int channelA = 2*i;
                int channelB = 2*i+1;
                ESP_ERROR_CHECK( ledc_set_duty(LEDC_HIGH_SPEED_MODE, channelA, left_duty) );
                ESP_ERROR_CHECK( ledc_set_duty(LEDC_HIGH_SPEED_MODE, channelB, (uint32_t)0) );
                ESP_ERROR_CHECK( ledc_update_duty(LEDC_HIGH_SPEED_MODE, channelA) );
                ESP_ERROR_CHECK( ledc_update_duty(LEDC_HIGH_SPEED_MODE, channelB) );
    
            }
            else if(motor_states[i] == -1){
                int channelA = 2*i;
                int channelB = 2*i+1;
                ESP_ERROR_CHECK( ledc_set_duty(LEDC_HIGH_SPEED_MODE, channelA, (uint32_t)0) );
                ESP_ERROR_CHECK( ledc_set_duty(LEDC_HIGH_SPEED_MODE, channelB, left_duty) );
                ESP_ERROR_CHECK( ledc_update_duty(LEDC_HIGH_SPEED_MODE, channelA) );
                ESP_ERROR_CHECK( ledc_update_duty(LEDC_HIGH_SPEED_MODE, channelB) );
    
            }
            else if (motor_states[i] == 0){
                int channelA = 2*i;
                int channelB = 2*i+1;
                ESP_ERROR_CHECK( ledc_set_duty(LEDC_HIGH_SPEED_MODE, channelA, (uint32_t)0) );
                ESP_ERROR_CHECK( ledc_set_duty(LEDC_HIGH_SPEED_MODE, channelB, (uint32_t)0) );
                ESP_ERROR_CHECK( ledc_update_duty(LEDC_HIGH_SPEED_MODE, channelA) );
                ESP_ERROR_CHECK( ledc_update_duty(LEDC_HIGH_SPEED_MODE, channelB) );
    
            }
            

        }
        vTaskDelay(15/portTICK_PERIOD_MS);
        //ESP_LOGI(TAG, "loop");

    }

}

void uart_listener(void * params){

    ESP_LOGI(TAG, "uart init");
    uart_config_t uart_config = {
        .baud_rate = BAUD_RATE,
        .data_bits = UART_DATA_8_BITS,
        .parity    = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    int intr_alloc_flags = 0;
    QueueHandle_t queue = NULL;
    
    ESP_LOGI(TAG, "uart driver install");
    ESP_ERROR_CHECK(uart_driver_install(UART_PORT_NUM, BUF_SIZE*2, 0, 10, &queue, intr_alloc_flags));
    ESP_ERROR_CHECK(uart_param_config(UART_PORT_NUM, &uart_config));
    ESP_ERROR_CHECK(uart_set_pin(UART_PORT_NUM, UART_TXD, UART_RXD, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
    ESP_LOGI(TAG, "uart driver install success");

    uint8_t *data = (uint8_t *) malloc(BUF_SIZE);
    

    char fl[2];

    while(1){
        int len = uart_read_bytes(UART_PORT_NUM, data, (BUF_SIZE-1), 20 / portTICK_PERIOD_MS);
        if (len) {
            data[len] = '\0';
            //ESP_LOGI(TAG, "Recv str: %s", (char *) data);
            fl[0] = data[0];
            fl[1] = '\0';
        }

        if(!strcmp((const char *)data,"echo")){ //'echo' will cause the system to echo the string
            uart_write_bytes(UART_PORT_NUM, (const char *) data, len);
            //ESP_LOGI(TAG, "Recv str: %s", (char *) data);
        }
        if(!strcmp((const char *)data,"reset")){ //'echo' will cause the system to echo the string
            uart_write_bytes(UART_PORT_NUM, (const char *) "aborting", 9);
            abort();
        }
        if(!strcmp((const char *)data,"r")){ //receiving r indicates that a read has been requested
        }

        if(!strcmp(fl,"e")){ //receiving r indicates that a read has been requested
        }   
        if(!strcmp(fl,"f")){ //receiving r indicates that a read has been requested
            //ESP_LOGI(TAG, "e received");
            //printf("%d\r\n", exposure);
        }                                                                 
        if(!strcmp(fl,"s")){ //receiving s indicates a status readout is requested
            for(int i = 0; i < NUM_SWITCHES; i++){
                ESP_LOGI(TAG, "switch %d:%d:%d", i, (int)switch_pins[i],(int)gpio_get_level(switch_pins[i]));
            }
            ESP_LOGI(TAG, "motors LCR");
            for(int i = 0; i < 3; i++){
                ESP_LOGI(TAG, "motor %d, state: %d", i, motor_states[i]);
                ESP_LOGI(TAG, "pin %d:%d", 2*i, (int)motor_pins[2*i]);
                ESP_LOGI(TAG, "pin %d:%d", 2*i+1, (int)motor_pins[2*i+1]);
            }
            ESP_LOGI(TAG, "state: %d", state);
        }
        vTaskDelay(1000/portTICK_PERIOD_MS);
        fl[0] = 0;
    }
}

void state_controller(void * params){

    ESP_LOGI(TAG, "state controller init");

    
    for(int i = 0; i < NUM_SWITCHES; i++){
        ESP_ERROR_CHECK(gpio_set_direction(switch_pins[i],GPIO_MODE_INPUT));
        ESP_ERROR_CHECK(gpio_set_pull_mode(switch_pins[i], GPIO_PULLUP_ONLY));
    }

    //switches: L, C, R, I, F
    while (1){
        switch (state){
            default:
                state = Start;
            case Start:
                if(gpio_get_level(switch_pins[4])){
                    state = Left_Close;
                }
                break;
            case Left_Close:
                if(gpio_get_level(switch_pins[3])){
                    state = Left_Open;
                }
                break;
            case Left_Open:
                if(gpio_get_level(switch_pins[0])){
                    state = Right_Close;
                }
                break;
            case Right_Close:
                if(gpio_get_level(switch_pins[3])){
                    state = Right_Open;
                }
                break;
            case Right_Open:
                if(gpio_get_level(switch_pins[2])){
                    state = Center_Close;
                }
                break;
            case Center_Close:
                if(gpio_get_level(switch_pins[3])){
                    state = Center_Open;
                }
                break;
            case Center_Open:
                if(gpio_get_level(switch_pins[1])){
                    state = Start;
                }
                break;

        }
        vTaskDelay(20/portTICK_PERIOD_MS);
    }
}

void app_main(void)
{
    // Set the LEDC peripheral configuration
    // xTaskCreatePinnedToCore(&icg_sh_gate, "icg_sh_gate", 4000, &handles, GATE_PRIORITY, &handles[0], 0); //pinned to core 0
    xTaskCreate(&motor_driver, "motor_driver", 6000, &handles, 3, &handles[0]); 
    xTaskCreate(&state_controller, "state_controller", 6000, &handles, 2, &handles[1]);
    xTaskCreate(&uart_listener, "uart_listener", 6000, &handles, 1, &handles[2]);//not pinned
}

void motor_pwm_init(int * pin_array)
{
    
}
