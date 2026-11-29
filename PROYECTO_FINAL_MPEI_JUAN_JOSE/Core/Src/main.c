/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Smart Ping-Pong ARM - v5.5
  *   - Brazo sincronizado (MG90S 180) y Garra 360 (SG90 continuo, 2 toques).
  *   - Apertura y cierre completos en 1 toque (O/C) sin mover el brazo.
  *   - Elevacion del brazo 100% manual (U/J), sin subirse solo al cerrar o guardar M/G.
  *   - I2C1 a 100 kHz, MPU6050 a 50 Hz, TCS34725 con balance y resta de fondo.
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <math.h>

/* USER CODE BEGIN PTD */
typedef enum {
    AUTO_ESPERAR_COLOR = 0,
    AUTO_IR_SEARCH_POINT,
    AUTO_SONDEO_EJE,
    AUTO_ACERCANDO_BOLA,
    AUTO_VERIFICAR_COLOR,
    AUTO_CAPTURAR_BOLA,
    AUTO_VOLVER_SEARCH_POINT,
    AUTO_IR_DROP_POINT,
    AUTO_DEPOSITAR,
    AUTO_VOLVER_HOME
} PasoAutonomo_t;
/* USER CODE END PTD */

/* USER CODE BEGIN PD */
// --- Pines Motores (Driver TB6612FNG) ---
#define MOTOR_STBY            GPIO_PIN_1   // PB1
#define MOTOR_AIN1            GPIO_PIN_4   // PA4
#define MOTOR_AIN2            GPIO_PIN_5   // PA5
#define MOTOR_BIN1            GPIO_PIN_14  // PB14
#define MOTOR_BIN2            GPIO_PIN_15  // PB15

// --- Boton Selector OLED (PB5 con Pull-Up) ---
#define BTN_OLED_PORT         GPIOB
#define BTN_OLED_PIN          GPIO_PIN_5

// --- LED RGB (Catodo Comun: 1=Enciende, 0=Apaga) ---
#define LED_ON                GPIO_PIN_SET
#define LED_OFF               GPIO_PIN_RESET
#define LED_R_PORT            GPIOB
#define LED_R_PIN             GPIO_PIN_8
#define LED_G_PORT            GPIOB
#define LED_G_PIN             GPIO_PIN_9
#define LED_B_PORT            GPIOA
#define LED_B_PIN             GPIO_PIN_10

// --- PWM Motores (20 kHz) y Control Suave ---
#define PWM_MAX               3599
#define PWM_MIN               800
#define VEL_MANUAL_LINEAL     2050
#define VEL_MANUAL_GIRO       1650
#define MANUAL_ACCEL_STEP     140
#define MANUAL_DECEL_STEP     220
#define MANUAL_TIMEOUT_MS     450U

#define KP_MANUAL_RUMBO       28.0f
#define KI_MANUAL_RUMBO       12.0f
#define KD_MANUAL_RUMBO       1.5f

#define VEL_AUTO_CRUCERO      2200
#define VEL_AUTO_BUSQUEDA     1800
#define VEL_AUTO_FINA         1600
#define VEL_AUTO_GIRO         2000

#define KP_RUMBO              40.0f
#define KI_RUMBO              8.0f
#define TRIM_DIRECCION        80

// --- Calibracion Odometrica y MPU ---
#define TICKS_POR_CM          0.96f
#define TICKS_GIRO_90         22
#define MAX_WAYPOINTS         32
#define MPU_PERIODO_MS        20U

// --- Bateria (LiPo): 3S -> corte 9.3 V ---
#define BAT_CELDAS            3
#define FACTOR_BATERIA        4.3f
#define VOLTAJE_MINIMO        (3.1f * (float)BAT_CELDAS)
#define BAT_HISTERESIS_V      0.5f
#define BAT_CONFIRMA_MS       1200U

// --- I2C (OLED SH1106 1.3", TCS34725 y MPU6050): 100 kHz ---
#define I2C_VELOCIDAD         100000
#define OLED_ADDR             0x78
#define TCS34725_ADDR         (0x29 << 1)
#define MPU6050_ADDR          (0x68 << 1)
#define TCS34725_CMD_BIT      0x80
#define OLED_TIMEOUT_CMD      20
#define OLED_TIMEOUT_DATA     50
#define OLED_CFG_MS           3000U
#define OLED_FORZAR_MS        2000U
#define OLED_RETRY_MS         1500U

// --- Calibracion Sensor de Color TCS34725 ---
#define HUE_ROJO              8.0f
#define HUE_AZUL              215.0f
#define HUE_VERDE             130.0f
#define HUE_AMARILLO          52.0f
#define RGB_SAT_MIN           0.22f
#define RGB_SAT_AZUL_MIN      0.18f
#define RGB_PRESENCIA_ABS     220.0f
#define RGB_PRESENCIA_REL     1.85f
#define RGB_PRESENCIA_OFF     160.0f
#define RGB_HUE_TOL           28.0f

// --- UART ESP32 (USART2) ---
#define RX_BUF_SIZE           64
#define TELEM_PERIODO_MS      250U

// --- Brazo (MG90S 180) y Garra Continua (SG90 360 - 2 Toques) ---
#define SERVO_US_MIN          500
#define SERVO_US_MAX          2500

#define HOMBRO_RECOLECTAR     2320
#define CODO_RECOLECTAR       748
#define HOMBRO_LLEVAR         650
#define CODO_LLEVAR           2360
#define BRAZO_PASO_T          0.008f
#define BRAZO_PERIODO_MS      20

#define GARRA_STOP            1500
#define GARRA_ABRIR           1720
#define GARRA_CERRAR          1280
#define GARRA_POSICIONAL      0            // 0 = servo de rotacion continua 360 grados
#define GARRA_PCT_ABIERTA     85.0f
#define GARRA_PCT_CERRADA     15.0f
#define GARRA_GRADOS_TOTAL    145.0f
#define GARRA_US_POR_GRADO    10.5f
#define GARRA_US_CENTRO       1500
#define GARRA_SENTIDO         (+1)
#define GARRA_TRIM_US         0
#define GARRA_VEL_PCT_S       120.0f
#define GARRA_T_ABRIR_MS      560
#define GARRA_T_CERRAR_MS     540

// --- Geometria Fisica (Sensores en borde frontal, Brazo extendido = 15 cm) ---
#define SHARP_APPROACH_RGB_CM     10.5f
#define DIST_LECTURA_RGB_CM       3.0f
#define ADVANCE_TO_RGB_CM         (SHARP_APPROACH_RGB_CM - DIST_LECTURA_RGB_CM)
#define MICRO_ADVANCE_RGB_CM      1.5f
#define DIST_BASE_PARA_BAJAR_CM   17.5f
#define BACKUP_BEFORE_LOWER_CM    (DIST_BASE_PARA_BAJAR_CM - DIST_LECTURA_RGB_CM)
#define ADVANCE_AFTER_EXTEND_CM   5.5f
#define BACKUP_REJECT_CM          9.0f
#define DEPOSITAR_BRAZO_ARRIBA    0

// --- Robustez, Sondeo Esferico y Tiempo de Ronda ---
#define BOOT_GUARD_MS         2000U
#define DIST_OBSTACULO_CM     15.0f
#define DIST_DETECCION_MAX    45.0f
#define DIST_DETECCION_MIN    9.5f
#define DIST_INICIO_SEARCH_CM 25.0f
#define ANGULO_INICIO_BARRIDO (-50.0f)
#define PASO_SONDEO_DEG       6
#define PASO_FINO_SONDEO_DEG  3
#define MAX_PASOS_SONDEO      38
#define MAX_RECHAZADOS        10
#define TIMEOUT_ESTADO_MS     25000U
#define TIMEOUT_BUSCAR_MS     50000U
#define TIMEOUT_RETORNO_MS    35000U
#define TIMEOUT_CAPTURA_MS    40000U
#define TIMEOUT_RONDA_MS      180000U
#define SIGNO_YAW             (-1.0f)
#define YAW_ADELANTO_DEG      1.0f
/* USER CODE END PD */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;
DMA_HandleTypeDef hdma_adc1;
I2C_HandleTypeDef hi2c1;
IWDG_HandleTypeDef hiwdg;
TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;
UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */
volatile uint16_t adc_buffer[3];
volatile int32_t enc_izq = 0;
volatile int32_t enc_der = 0;
volatile int8_t  dir_izq = 0, dir_der = 0;
float error_rumbo_int = 0.0f;

float voltaje_pin_pb0    = 0.0f;
float voltaje_bateria    = 11.6f;
float distancia_sharp_cm = 80.0f;
float sharp_filtrado     = 80.0f;
float temperatura_c      = 25.0f;
char  color_detectado    = 'N';
char  color_estable      = 'N';
char  color_objetivo     = 'N';
uint8_t color_confirmado = 0;

static uint8_t  tcs_fallos = 0;
static uint32_t t_tcs_reinit = 0, t_tcs_verif = 0;
uint8_t  tcs_reinits = 0;
static char    col_hist[5] = {'N','N','N','N','N'};
static uint8_t col_idx = 0;
uint16_t tcs_c = 0, tcs_r = 0, tcs_g = 0, tcs_b = 0;

// Control manual con mantenimiento de rumbo (IMU + Anti-patinaje)
int32_t manual_obj_izq       = 0;
int32_t manual_obj_der       = 0;
int32_t manual_act_izq       = 0;
int32_t manual_act_der       = 0;
int32_t manual_vel_lin       = 0;
uint8_t manual_recto_activo  = 0;
int8_t  manual_dir_recto     = 0;
float   rumbo_manual_obj     = 0.0f;
float   manual_err_int       = 0.0f;
float   manual_err_prev      = 0.0f;
int32_t manual_enc_i0        = 0;
int32_t manual_enc_d0        = 0;

// Deteccion conservadora de patinaje de rueda derecha
uint8_t  patinando_der       = 0;
uint32_t t_patinando_hasta   = 0;

// MPU6050 (Yaw)
float gyro_z_offset = 0.0f;
float yaw_actual = 0.0f;
uint32_t ultimo_tiempo_imu = 0;
uint8_t  calibrando = 0;

// Odometria continua y grabacion de trayectoria manual (Z -> G -> M)
volatile int32_t odo_izq = 0, odo_der = 0;
int32_t  odo_prev_i = 0, odo_prev_d = 0;
float    pos_x = 0.0f, pos_y = 0.0f;
float    yaw_prev_odo = 0.0f;

float    ruta_x[MAX_WAYPOINTS],  ruta_y[MAX_WAYPOINTS];
float    ruta2_x[MAX_WAYPOINTS], ruta2_y[MAX_WAYPOINTS];
uint8_t  num_wp1 = 0, num_wp2 = 0;
uint8_t  wp_idx = 0;
uint8_t  rec_fase = 0;
uint8_t  retornando_desde_drop = 0;
float    rumbo_seg = 0.0f;

float    search_x = 0.0f, search_y = 0.0f, search_yaw = 0.0f;
uint8_t  search_saved = 0;
float    drop_x = 0.0f, drop_y = 0.0f, drop_yaw = 0.0f;
uint8_t  drop_saved = 0;

// Variables de navegacion, sondeo frontal y deteccion del punto mas salido de la esfera
float    nav_dist              = 0.0f;
int16_t  ang_nav               = 0;
uint8_t  nav_fase              = 0;
int16_t  ang_align             = 0;
uint8_t  align_intentos        = 0;
float    nav_d_obst            = 0.0f;

uint8_t  fase_sondeo           = 0;
uint8_t  pasos_sondeo          = 0;
uint8_t  sondeo_barrido_init   = 0;
uint8_t  obj_detectando        = 0;
uint8_t  obj_pasos_ancho       = 0;
float    dist_min_bola         = 80.0f;
float    yaw_min_1             = 0.0f;
float    yaw_min_2             = 0.0f;
uint32_t t_sondeo_pausa        = 0;
float    dist_bola_detectada   = 0.0f;
float    yaw_bola_detectada    = 0.0f;
uint8_t  micro_avance_rgb      = 0;
float    yaw_rechazados[MAX_RECHAZADOS];
uint8_t  num_rechazados        = 0;

// Modos y Estados
uint8_t  modo_autonomo        = 0;
PasoAutonomo_t paso_auto      = AUTO_ESPERAR_COLOR;
uint32_t t_paso_auto          = 0;
uint32_t t_inicio_ronda       = 0;
uint32_t ronda_s              = 0;
uint8_t  timeouts_ronda       = 0;
uint8_t  intentos_captura     = 0;
uint8_t  pelotas_recolectadas = 0;
uint8_t  pelotas_depositadas  = 0;

uint32_t t_led_blanco_hasta   = 0;
uint32_t t_led_deposito_hasta = 0;
uint32_t t_led_error_hasta    = 0;

volatile uint8_t rx_ring[RX_BUF_SIZE];
volatile uint8_t rx_head = 0, rx_tail = 0;
volatile uint8_t uart_rearm_pend = 0;
uint8_t  rx_byte;
uint8_t  ultimo_byte = '-';
uint32_t tiempo_ultimo_comando = 0;

uint8_t  oled_ok = 0;
uint8_t  oled_reinit_pend = 0;
uint32_t t_oled_reinit = 0;
uint8_t  rgb_ok  = 0;
uint8_t  rgb_reinit_pend = 0;
uint8_t  mpu_ok  = 0;

// Estado del brazo y garra iniciando en GARRA_PCT_CERRADA (detenida en 1500 us)
float    brazo_t       = 1.0f;
float    brazo_t_obj   = 1.0f;
int16_t  hombro_act    = HOMBRO_LLEVAR;
int16_t  codo_act      = CODO_LLEVAR;
int16_t  garra_pwm     = GARRA_STOP;
uint32_t t_brazo       = 0;
uint32_t t_telem       = 0;
char     rst_causa[8]  = "PIN";
uint8_t  bat_baja      = 0;
uint8_t  fase_aux      = 0;
uint32_t t_fase        = 0;
uint8_t  i2c_fallos    = 0;
float    garra_pct     = GARRA_PCT_CERRADA;
float    garra_pct_obj = GARRA_PCT_CERRADA;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_ADC1_Init(void);
static void MX_I2C1_Init(void);
static void MX_TIM1_Init(void);
static void MX_TIM2_Init(void);
static void MX_TIM3_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_IWDG_Init(void);

/* USER CODE BEGIN PFP */
void OLED_Init(void);
void OLED_Clear(void);
void OLED_Resync(void);
uint8_t OLED_SetCursor(uint8_t x, uint8_t y);
void OLED_PrintString(const char *str);
void OLED_Linea(uint8_t page, const char *txt);
void OLED_DrawBitmap(uint8_t x, uint8_t page, const uint8_t *bmp, uint8_t w, uint8_t h);

uint8_t TCS34725_Init(void);
char    TCS34725_LeerColor(uint8_t *muestra_nueva);
uint8_t MPU6050_Init(void);
void    MPU6050_Calibrar(void);
void    MPU6050_ActualizarYaw(void);

void LED_RGB_Set(uint8_t r, uint8_t g, uint8_t b);
void LED_RGB_Actualizar(void);

void Motores_Control(int32_t pwm_izq, int32_t pwm_der);
void Motores_Frenar(void);
void Motores_Manual_Set(int32_t obj_izq, int32_t obj_der);
void Motores_Manual_Actualizar(void);

void Brazo_SetPosicion(uint8_t pos_arriba);
void Garra_Abrir(void);
void Garra_Cerrar(void);
void Garra_Detener(void);
uint8_t Garra_Lista(void);
void Brazo_Actualizar(void);
uint8_t Brazo_Listo(void);
void I2C1_Recuperar(void);

void Actualizar_Sensores(void);
void Odometria_Actualizar(void);
void Control_Comandos(char comando);
void Ejecutar_Modo_Autonomo(void);
void Telemetria_Enviar(void);
/* USER CODE END PFP */

/* USER CODE BEGIN 0 */
static const uint8_t Font5x7[][5] = {
    {0x00,0x00,0x00,0x00,0x00},{0x00,0x00,0x5F,0x00,0x00},{0x00,0x07,0x00,0x07,0x00},{0x14,0x7F,0x14,0x7F,0x14},
    {0x24,0x2A,0x7F,0x2A,0x12},{0x23,0x13,0x08,0x64,0x62},{0x36,0x49,0x55,0x22,0x50},{0x00,0x05,0x03,0x00,0x00},
    {0x00,0x1C,0x22,0x41,0x00},{0x00,0x41,0x22,0x1C,0x00},{0x14,0x08,0x3E,0x08,0x14},{0x08,0x08,0x3E,0x08,0x08},
    {0x00,0x50,0x30,0x00,0x00},{0x08,0x08,0x08,0x08,0x08},{0x00,0x60,0x60,0x00,0x00},{0x20,0x10,0x08,0x04,0x02},
    {0x3E,0x51,0x49,0x45,0x3E},{0x00,0x42,0x7F,0x40,0x00},{0x42,0x61,0x51,0x49,0x46},{0x21,0x41,0x45,0x4B,0x31},
    {0x18,0x14,0x12,0x7F,0x10},{0x27,0x45,0x45,0x45,0x39},{0x3C,0x4A,0x49,0x49,0x30},{0x01,0x71,0x09,0x05,0x03},
    {0x36,0x49,0x49,0x49,0x36},{0x06,0x49,0x49,0x29,0x1E},{0x00,0x36,0x36,0x00,0x00},{0x00,0x56,0x36,0x00,0x00},
    {0x08,0x14,0x22,0x41,0x00},{0x14,0x14,0x14,0x14,0x14},{0x00,0x41,0x22,0x14,0x08},{0x02,0x01,0x51,0x09,0x06},
    {0x32,0x49,0x79,0x41,0x3E},{0x7E,0x11,0x11,0x11,0x7E},{0x7F,0x49,0x49,0x49,0x36},{0x3E,0x41,0x41,0x41,0x22},
    {0x7F,0x41,0x41,0x22,0x1C},{0x7F,0x49,0x49,0x49,0x41},{0x7F,0x09,0x09,0x09,0x01},{0x3E,0x41,0x49,0x49,0x7A},
    {0x7F,0x08,0x08,0x08,0x7F},{0x00,0x41,0x7F,0x41,0x00},{0x20,0x40,0x41,0x3F,0x01},{0x7F,0x08,0x14,0x22,0x41},
    {0x7F,0x40,0x40,0x40,0x40},{0x7F,0x02,0x0C,0x02,0x7F},{0x7F,0x04,0x08,0x10,0x7F},{0x3E,0x41,0x41,0x41,0x3E},
    {0x7F,0x09,0x09,0x09,0x06},{0x3E,0x41,0x51,0x21,0x5E},{0x7F,0x09,0x19,0x29,0x46},{0x46,0x49,0x49,0x49,0x31},
    {0x01,0x01,0x7F,0x01,0x01},{0x3F,0x40,0x40,0x40,0x3F},{0x1F,0x20,0x40,0x20,0x1F},{0x3F,0x40,0x38,0x40,0x3F},
    {0x63,0x14,0x08,0x14,0x63},{0x07,0x08,0x70,0x08,0x07},{0x61,0x51,0x49,0x45,0x43},{0x00,0x7F,0x41,0x41,0x00},
    {0x02,0x04,0x08,0x10,0x20},{0x00,0x41,0x41,0x7F,0x00},{0x04,0x02,0x01,0x02,0x04},{0x40,0x40,0x40,0x40,0x40},
    {0x00,0x01,0x02,0x04,0x00},{0x20,0x54,0x54,0x54,0x78},{0x7F,0x48,0x44,0x44,0x38},{0x38,0x44,0x44,0x44,0x20},
    {0x38,0x44,0x44,0x48,0x7F},{0x38,0x54,0x54,0x54,0x18},{0x08,0x7E,0x09,0x01,0x02},{0x0C,0x52,0x52,0x52,0x3E},
    {0x7F,0x08,0x04,0x04,0x78},{0x00,0x44,0x7D,0x40,0x00},{0x20,0x40,0x44,0x3D,0x00},{0x7F,0x10,0x28,0x44,0x00},
    {0x00,0x41,0x7F,0x40,0x00},{0x7C,0x04,0x18,0x04,0x78},{0x7C,0x08,0x04,0x04,0x78},{0x38,0x44,0x44,0x44,0x38},
    {0x7C,0x14,0x14,0x14,0x08},{0x08,0x14,0x14,0x18,0x7C},{0x7C,0x08,0x04,0x04,0x08},{0x48,0x54,0x54,0x54,0x20},
    {0x04,0x3F,0x44,0x40,0x20},{0x3C,0x40,0x40,0x20,0x7C},{0x1C,0x20,0x40,0x20,0x1C},{0x3C,0x40,0x30,0x40,0x3C},
    {0x44,0x28,0x10,0x28,0x44},{0x0C,0x50,0x50,0x50,0x3C},{0x44,0x64,0x54,0x4C,0x44},{0x00,0x08,0x36,0x41,0x00},
    {0x00,0x00,0x7F,0x00,0x00},{0x00,0x41,0x36,0x08,0x00},{0x08,0x08,0x2A,0x1C,0x08}
};

static uint32_t t_obst_bloqueo = 0;

static float Normalizar_Angulo(float a) {
    while (a > 180.0f)  a -= 360.0f;
    while (a < -180.0f) a += 360.0f;
    return a;
}

// ============================================================================
// RECUPERACION DEL BUS I2C
// ============================================================================
void I2C1_Recuperar(void) {
    GPIO_InitTypeDef gi = {0};
    HAL_I2C_DeInit(&hi2c1);
    gi.Pin = GPIO_PIN_6 | GPIO_PIN_7;
    gi.Mode = GPIO_MODE_OUTPUT_OD; gi.Pull = GPIO_NOPULL; gi.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOB, &gi);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, GPIO_PIN_SET);
    for (int i = 0; i < 9; i++) {
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_RESET); for (volatile int k = 0; k < 300; k++) {}
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_SET);   for (volatile int k = 0; k < 300; k++) {}
    }
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, GPIO_PIN_RESET); for (volatile int k = 0; k < 300; k++) {}
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_SET);   for (volatile int k = 0; k < 300; k++) {}
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, GPIO_PIN_SET);   for (volatile int k = 0; k < 300; k++) {}
    MX_I2C1_Init();
    i2c_fallos = 0;
    oled_reinit_pend = 1;
    rgb_reinit_pend = 1;
}

static void I2C_Resultado(HAL_StatusTypeDef st) {
    if (st == HAL_OK) { i2c_fallos = 0; return; }
    if (++i2c_fallos >= 4) I2C1_Recuperar();
}

// ============================================================================
// PANTALLA OLED 1.3" (SH1106 - 132 COLUMNAS CON OFFSET +2)
// ============================================================================
static char oled_prev[8][22];
static uint32_t oled_t_forz[8];

static HAL_StatusTypeDef OLED_WriteCommand(uint8_t cmd) {
    HAL_IWDG_Refresh(&hiwdg);
    HAL_StatusTypeDef st = HAL_I2C_Mem_Write(&hi2c1, OLED_ADDR, 0x00, 1, &cmd, 1, OLED_TIMEOUT_CMD);
    I2C_Resultado(st);
    return st;
}

static HAL_StatusTypeDef OLED_WriteData(uint8_t *data, uint16_t size) {
    HAL_IWDG_Refresh(&hiwdg);
    HAL_StatusTypeDef st = HAL_I2C_Mem_Write(&hi2c1, OLED_ADDR, 0x40, 1, data, size, OLED_TIMEOUT_DATA);
    I2C_Resultado(st);
    return st;
}

static void OLED_Init_Internal(uint8_t cold_boot) {
    static const uint8_t init_seq[] = {
        0xAE, 0x20, 0x02, 0xB0, 0xC8, 0x00, 0x10, 0x40, 0x81,
        0x7F, 0xA1, 0xA6, 0xA8, 0x3F, 0xA4, 0xD3, 0x00, 0xD5,
        0xF0, 0xD9, 0x22, 0xDA, 0x12, 0xDB, 0x20, 0xAD, 0x8B,
        0x8D, 0x14, 0xAF
    };
    HAL_IWDG_Refresh(&hiwdg);
    if (HAL_I2C_IsDeviceReady(&hi2c1, OLED_ADDR, 1, 15) != HAL_OK) {
        oled_reinit_pend = 1;
        t_oled_reinit = HAL_GetTick();
        return;
    }
    if (!cold_boot) {
        OLED_Resync();
        OLED_Clear();
        memset(oled_prev, 0, sizeof(oled_prev));
        memset(oled_t_forz, 0, sizeof(oled_t_forz));
        t_oled_reinit = 0;
        return;
    }
    HAL_Delay(100);
    for (uint8_t i = 0; i < sizeof(init_seq); i++) {
        if (OLED_WriteCommand(init_seq[i]) != HAL_OK) {
            t_oled_reinit = HAL_GetTick();
            return;
        }
    }
    OLED_Clear();
    t_oled_reinit = 0;
}

void OLED_Init(void) {
    OLED_Init_Internal(1);
}

void OLED_Resync(void) {
    static const uint8_t seq[] = {
        0x20, 0x02, 0xC8, 0x40, 0x81, 0x7F, 0xA1, 0xA6, 0xA8, 0x3F, 0xA4, 0xD3, 0x00,
        0xD5, 0xF0, 0xD9, 0x22, 0xDA, 0x12, 0xDB, 0x20, 0xAD, 0x8B, 0x8D, 0x14, 0xAF
    };
    HAL_IWDG_Refresh(&hiwdg);
    HAL_StatusTypeDef st = HAL_I2C_Mem_Write(&hi2c1, OLED_ADDR, 0x00, 1, (uint8_t*)seq, sizeof(seq), OLED_TIMEOUT_CMD);
    I2C_Resultado(st);
}

void OLED_Clear(void) {
    uint8_t zero[132] = {0};
    memset(oled_prev, 0, sizeof(oled_prev));
    for (uint8_t i = 0; i < 8; i++) {
        uint8_t cmds[3] = { (uint8_t)(0xB0 + i), 0x10, 0x00 };
        HAL_IWDG_Refresh(&hiwdg);
        HAL_StatusTypeDef st = HAL_I2C_Mem_Write(&hi2c1, OLED_ADDR, 0x00, 1, cmds, 3, OLED_TIMEOUT_CMD);
        I2C_Resultado(st);
        if (st != HAL_OK) return;
        if (OLED_WriteData(zero, 132) != HAL_OK) return;
    }
}

uint8_t OLED_SetCursor(uint8_t x, uint8_t y) {
    uint8_t col = x + 2;
    uint8_t cmds[3] = {
        (uint8_t)(0xB0 + y),
        (uint8_t)(((col & 0xF0) >> 4) | 0x10),
        (uint8_t)(col & 0x0F)
    };
    HAL_IWDG_Refresh(&hiwdg);
    HAL_StatusTypeDef st = HAL_I2C_Mem_Write(&hi2c1, OLED_ADDR, 0x00, 1, cmds, 3, OLED_TIMEOUT_CMD);
    I2C_Resultado(st);
    return (st == HAL_OK) ? 1 : 0;
}

void OLED_PrintString(const char *str) {
    uint8_t line[126]; uint16_t n = 0;
    while (*str && (n + 6) <= sizeof(line)) {
        if (*str >= 32 && *str <= 126) {
            memcpy(&line[n], Font5x7[*str - 32], 5);
            line[n + 5] = 0x00;
            n += 6;
        }
        str++;
    }
    if (n) OLED_WriteData(line, n);
}

void OLED_Linea(uint8_t page, const char *txt) {
    if (page >= 8U) return;
    char pad[22];
    snprintf(pad, sizeof(pad), "%-21.21s", txt);
    uint32_t ahora = HAL_GetTick();
    if (strcmp(pad, oled_prev[page]) == 0 && (ahora - oled_t_forz[page]) < OLED_FORZAR_MS) return;
    if (OLED_SetCursor(0, page)) {
        OLED_PrintString(pad);
        strcpy(oled_prev[page], pad);
        oled_t_forz[page] = ahora;
    } else {
        oled_prev[page][0] = '\0';
    }
}

static const uint8_t cat_frame1[128] = {
  0x00,0x00,0x00,0x00,0x00,0x00,0x00,0xFF,0xFE,0xFC,0xF8,0xF0,0xF0,0xF0,0xF0,0xF0,
  0xF0,0xF0,0xF8,0xFC,0xFE,0xFF,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
  0x00,0x00,0x00,0x20,0x20,0xC0,0xC0,0xFF,0xFF,0xFF,0xE3,0xE3,0xFF,0x7F,0xBF,0x7F,
  0xFF,0xE3,0xE3,0xFF,0xFF,0xFF,0xC0,0xC0,0x20,0x26,0x1E,0xFE,0xF8,0xE0,0x00,0x00,
  0x00,0x00,0x00,0x01,0x01,0x00,0xE0,0xF0,0xF8,0xFD,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,
  0xFF,0xFF,0xFF,0xFD,0xF8,0xF0,0xE0,0x00,0x01,0x01,0xE0,0xFF,0xFF,0x0F,0x00,0x00,
  0x00,0x00,0x00,0x00,0x00,0x00,0x07,0x0F,0x1F,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,
  0xFF,0xFF,0xFF,0xFF,0x1F,0x0F,0x3F,0x18,0x18,0x0C,0x0F,0x0F,0x07,0x00,0x00,0x00
};

static const uint8_t cat_frame2[128] = {
  0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0xFF,0xFE,0xFC,0xF8,0xF0,0xF0,0xF0,
  0xF0,0xF0,0xF0,0xF0,0xF8,0xFC,0xFE,0xFF,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
  0x00,0x00,0x00,0x00,0x00,0x20,0x20,0xC0,0xC0,0xFF,0xFF,0xFF,0xE3,0xE3,0xFF,0x7F,
  0xBF,0x7F,0xFF,0xE3,0xE3,0xFF,0xFF,0xFF,0xC0,0xC0,0x20,0x20,0x00,0x00,0x00,0x00,
  0x00,0x00,0x00,0x00,0x00,0x01,0xE1,0xF0,0xF8,0xFC,0xFE,0xFF,0xFF,0xFF,0xFF,0xFF,
  0xFF,0xFF,0xFF,0xFF,0xFB,0xF1,0xE0,0x00,0x00,0x00,0x01,0x01,0x00,0x00,0x00,0x00,
  0x00,0x00,0x00,0x00,0x00,0x00,0x07,0x0F,0x1F,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,
  0xFF,0xFF,0xFF,0xFF,0x1F,0x0F,0x77,0x70,0x70,0x70,0x70,0x70,0x7C,0x0F,0x03,0x00
};

void OLED_DrawBitmap(uint8_t x, uint8_t page, const uint8_t *bmp, uint8_t w, uint8_t h) {
    for (uint8_t p = 0; p < (h / 8); p++) {
        if (!OLED_SetCursor(x, page + p)) return;
        if (OLED_WriteData((uint8_t*)&bmp[p * w], w) != HAL_OK) return;
    }
}

// ============================================================================
// SENSOR DE COLOR TCS34725 (Balance LED frio + Resta de fondo + Histeresis)
// ============================================================================
static const uint8_t TCS_ATIME[6] = {0xEB, 0xEB, 0xEB, 0xF6, 0xFC, 0xFF};
static const uint8_t TCS_GAIN [6] = {0x02, 0x01, 0x00, 0x00, 0x00, 0x00};
static const float   TCS_SENS [6] = {336.0f, 84.0f, 21.0f, 10.0f, 4.0f, 1.0f};
static const char    COLOR_LETRA[4] = {'R', 'B', 'G', 'Y'};

static uint8_t  tcs_nivel = 1;
static uint8_t  tcs_hold  = 0;
static char     tcs_ult_raw = 'N';
static uint32_t t_tcs_dato = 0;
static uint8_t  tcs_calibrar_pend = 0;
static uint8_t  tcs_id = 0;
static float    tcs_kr = 1.22f, tcs_kg = 1.00f, tcs_kb = 0.70f;
static float    tcs_base_c = -1.0f;
static float    tcs_base_r = 0.0f, tcs_base_g = 0.0f, tcs_base_b = 0.0f;
static uint8_t  tcs_presente = 0;
static uint16_t tcs_muestras = 0;
static float    tcs_hx = 1.0f, tcs_hy = 0.0f, tcs_sat_f = 0.0f;
static float    tcs_hue = 0.0f, tcs_sat = 0.0f;
static float    hue_c[4]   = {HUE_ROJO, HUE_AZUL, HUE_VERDE, HUE_AMARILLO};
static float    sat_min[4] = {RGB_SAT_MIN, RGB_SAT_AZUL_MIN, RGB_SAT_MIN, RGB_SAT_MIN};

static float Clamp_Gain(float v) {
    if (v < 0.45f) return 0.45f;
    if (v > 2.20f) return 2.20f;
    return v;
}

static uint8_t TCS_MejorNivel(float pico_norm) {
    for (uint8_t l = 0; l < 6U; l++) {
        float maxc = (float)(256U - TCS_ATIME[l]) * 1024.0f;
        if (maxc > 65535.0f) maxc = 65535.0f;
        if (pico_norm * TCS_SENS[l] <= 0.40f * maxc) return l;
    }
    return 5;
}

static void TCS34725_AplicarNivel(void) {
    uint8_t v = TCS_ATIME[tcs_nivel];
    HAL_I2C_Mem_Write(&hi2c1, TCS34725_ADDR, TCS34725_CMD_BIT | 0x01, 1, &v, 1, 15);
    v = TCS_GAIN[tcs_nivel];
    HAL_I2C_Mem_Write(&hi2c1, TCS34725_ADDR, TCS34725_CMD_BIT | 0x0F, 1, &v, 1, 15);
}

uint8_t TCS34725_Init(void) {
    uint8_t val, ok = 1, idb[3];
    HAL_IWDG_Refresh(&hiwdg);
    if (HAL_I2C_IsDeviceReady(&hi2c1, TCS34725_ADDR, 2, 15) != HAL_OK) return 0;

    if (HAL_I2C_Mem_Read(&hi2c1, TCS34725_ADDR, TCS34725_CMD_BIT | 0x20 | 0x12, 1, idb, 3, 20) == HAL_OK) tcs_id = idb[0];

    val = 0x01;
    if (HAL_I2C_Mem_Write(&hi2c1, TCS34725_ADDR, TCS34725_CMD_BIT | 0x00, 1, &val, 1, 20) != HAL_OK) ok = 0;
    HAL_Delay(3);
    val = 0x03;
    if (HAL_I2C_Mem_Write(&hi2c1, TCS34725_ADDR, TCS34725_CMD_BIT | 0x00, 1, &val, 1, 20) != HAL_OK) ok = 0;
    val = TCS_ATIME[tcs_nivel];
    if (HAL_I2C_Mem_Write(&hi2c1, TCS34725_ADDR, TCS34725_CMD_BIT | 0x01, 1, &val, 1, 20) != HAL_OK) ok = 0;
    val = TCS_GAIN[tcs_nivel];
    if (HAL_I2C_Mem_Write(&hi2c1, TCS34725_ADDR, TCS34725_CMD_BIT | 0x0F, 1, &val, 1, 20) != HAL_OK) ok = 0;
    return ok;
}

static void TCS34725_Despertar(void) {
    uint8_t val = 0x01;
    HAL_I2C_Mem_Write(&hi2c1, TCS34725_ADDR, TCS34725_CMD_BIT | 0x00, 1, &val, 1, 15);
    HAL_Delay(3);
    val = 0x03;
    HAL_I2C_Mem_Write(&hi2c1, TCS34725_ADDR, TCS34725_CMD_BIT | 0x00, 1, &val, 1, 15);
    TCS34725_AplicarNivel();
}

static void TCS34725_Verificar(void) {
    uint8_t b[4];
    HAL_IWDG_Refresh(&hiwdg);
    if (HAL_I2C_Mem_Read(&hi2c1, TCS34725_ADDR, TCS34725_CMD_BIT | 0x20 | 0x00, 1, b, 4, 15) != HAL_OK) return;
    if ((b[0] & 0x03) != 0x03 || b[1] != TCS_ATIME[tcs_nivel]) {
        tcs_reinits++;
        TCS34725_Despertar();
        tcs_hold = 2;
    }
}

char TCS34725_LeerColor(uint8_t *muestra_nueva) {
    static uint8_t sin_avalid = 0;
    uint32_t now = HAL_GetTick();
    if (muestra_nueva) *muestra_nueva = 0;

    if (!rgb_ok || rgb_reinit_pend) {
        tcs_c = tcs_r = tcs_g = tcs_b = 0;
        tcs_presente = 0; tcs_muestras = 0;
        if (rgb_reinit_pend || (now - t_tcs_reinit) >= 500U) {
            rgb_reinit_pend = 0;
            t_tcs_reinit = now;
            rgb_ok = TCS34725_Init();
            tcs_fallos = 0;
            sin_avalid = 0;
            tcs_hold = 2;
        }
        if (!rgb_ok) return 'N';
    }

    uint8_t raw[9];
    HAL_IWDG_Refresh(&hiwdg);
    HAL_StatusTypeDef st = HAL_I2C_Mem_Read(&hi2c1, TCS34725_ADDR, TCS34725_CMD_BIT | 0x20 | 0x13, 1, raw, 9, 25);
    I2C_Resultado(st);
    if (st != HAL_OK) {
        tcs_c = tcs_r = tcs_g = tcs_b = 0;
        tcs_presente = 0; tcs_muestras = 0;
        tcs_ult_raw = 'N';
        if (muestra_nueva) *muestra_nueva = 1;
        if (++tcs_fallos >= 3) { rgb_ok = 0; t_tcs_reinit = now; }
        return 'N';
    }
    tcs_fallos = 0;

    if ((raw[0] & 0x01) == 0) {
        if (++sin_avalid >= 10) {
            sin_avalid = 0;
            tcs_reinits++;
            TCS34725_Despertar();
            tcs_hold = 2;
        }
        if ((now - t_tcs_dato) < 300U) return tcs_ult_raw;
        tcs_presente = 0; tcs_muestras = 0;
        tcs_ult_raw = 'N';
        if (muestra_nueva) *muestra_nueva = 1;
        return 'N';
    }
    sin_avalid = 0;

    if ((now - t_tcs_verif) >= 500U) {
        t_tcs_verif = now;
        TCS34725_Verificar();
    }

    uint16_t c = (uint16_t)(raw[2] << 8) | raw[1];
    uint16_t r = (uint16_t)(raw[4] << 8) | raw[3];
    uint16_t g = (uint16_t)(raw[6] << 8) | raw[5];
    uint16_t b = (uint16_t)(raw[8] << 8) | raw[7];

    {
        uint32_t maxc = (uint32_t)(256U - TCS_ATIME[tcs_nivel]) * 1024U;
        if (maxc > 65535U) maxc = 65535U;
        uint16_t pico = c;
        if (r > pico) pico = r;
        if (g > pico) pico = g;
        if (b > pico) pico = b;

        if (tcs_hold) { tcs_hold--; return tcs_ult_raw; }

        if ((uint32_t)pico * 100U >= maxc * 88U) {
            if (tcs_nivel < 5) {
                tcs_nivel = (uint8_t)((tcs_nivel + 2U > 5U) ? 5U : (tcs_nivel + 2U));
                TCS34725_AplicarNivel();
                tcs_hold = 3;
            }
            return tcs_ult_raw;
        }
        if ((uint32_t)pico * 100U < maxc * 5U && tcs_nivel > 0) {
            uint8_t nl = TCS_MejorNivel((float)pico / TCS_SENS[tcs_nivel]);
            if (nl < tcs_nivel) {
                tcs_nivel = nl;
                TCS34725_AplicarNivel();
                tcs_hold = 3;
                return tcs_ult_raw;
            }
        }
    }

    if (muestra_nueva) *muestra_nueva = 1;
    t_tcs_dato = now;
    float k  = 84.0f / TCS_SENS[tcs_nivel];
    float cn = (float)c * k;
    float rr = (float)r * k, gg = (float)g * k, bb = (float)b * k;

    if (tcs_base_c < 0.0f) {
        tcs_base_c = cn;
        tcs_base_r = rr;
        tcs_base_g = gg;
        tcs_base_b = bb;
        tcs_presente = 0;
    } else {
        float umb_on  = fmaxf(RGB_PRESENCIA_ABS, tcs_base_c * RGB_PRESENCIA_REL + 15.0f);
        float umb_off = fmaxf(RGB_PRESENCIA_OFF, tcs_base_c * 1.65f + 8.0f);

        if (!tcs_presente) {
            if (cn >= umb_on) tcs_presente = 1;
        } else {
            if (cn < umb_off) tcs_presente = 0;
        }

        if (cn < tcs_base_c) {
            tcs_base_c += 0.25f * (cn - tcs_base_c);
            tcs_base_r += 0.25f * (rr - tcs_base_r);
            tcs_base_g += 0.25f * (gg - tcs_base_g);
            tcs_base_b += 0.25f * (bb - tcs_base_b);
        } else if (!tcs_presente) {
            tcs_base_c += 0.01f * (cn - tcs_base_c);
            tcs_base_r += 0.01f * (rr - tcs_base_r);
            tcs_base_g += 0.01f * (gg - tcs_base_g);
            tcs_base_b += 0.01f * (bb - tcs_base_b);
        }
    }

    if (tcs_presente) { if (tcs_muestras < 65535U) tcs_muestras++; } else tcs_muestras = 0;

    if (tcs_calibrar_pend) {
        tcs_calibrar_pend = 0;
        if ((tcs_presente || cn >= RGB_PRESENCIA_ABS) && rr > 5.0f && gg > 5.0f && bb > 5.0f) {
            float prom = (rr + gg + bb) / 3.0f;
            tcs_kr = Clamp_Gain(prom / rr);
            tcs_kg = Clamp_Gain(prom / gg);
            tcs_kb = Clamp_Gain(prom / bb);
            t_led_blanco_hasta = now + 400U;
        } else {
            t_led_error_hasta = now + 800U;
        }
    }

    float r_net = rr - 0.70f * tcs_base_r; if (r_net < 0.0f) r_net = 0.0f;
    float g_net = gg - 0.70f * tcs_base_g; if (g_net < 0.0f) g_net = 0.0f;
    float b_net = bb - 0.70f * tcs_base_b; if (b_net < 0.0f) b_net = 0.0f;

    float R = r_net * tcs_kr, G = g_net * tcs_kg, B = b_net * tcs_kb;

    tcs_c = (uint16_t)((cn > 65535.0f) ? 65535.0f : cn);
    if (!tcs_presente) {
        tcs_r = tcs_g = tcs_b = 0;
        tcs_hue = 0.0f; tcs_sat = 0.0f;
        tcs_ult_raw = 'N';
        return 'N';
    }

    float sum = R + G + B;
    if (sum < 1.0f) sum = 1.0f;
    tcs_r = (uint16_t)(100.0f * R / sum);
    tcs_g = (uint16_t)(100.0f * G / sum);
    tcs_b = (uint16_t)(100.0f * B / sum);

    float mx = R; if (G > mx) mx = G; if (B > mx) mx = B;
    float mn = R; if (G < mn) mn = G; if (B < mn) mn = B;
    float d = mx - mn;
    float sat = (mx > 1.0f) ? (d / mx) : 0.0f;
    float h = 0.0f;
    if (d > 0.5f) {
        if (mx == R)      h = 60.0f * fmodf((G - B) / d, 6.0f);
        else if (mx == G) h = 60.0f * (((B - R) / d) + 2.0f);
        else              h = 60.0f * (((R - G) / d) + 4.0f);
        if (h < 0.0f) h += 360.0f;
    }
    tcs_hue = h; tcs_sat = sat;

    float hr = h * 0.0174533f;
    if (tcs_muestras <= 1U) {
        tcs_hx = cosf(hr); tcs_hy = sinf(hr); tcs_sat_f = sat;
    } else {
        tcs_hx    += 0.4f * (cosf(hr) - tcs_hx);
        tcs_hy    += 0.4f * (sinf(hr) - tcs_hy);
        tcs_sat_f += 0.4f * (sat - tcs_sat_f);
    }

    char res = 'N';
    if (d > 0.5f) {
        float mejor = 999.0f;
        int8_t bi = -1;
        for (uint8_t i = 0; i < 4U; i++) {
            float dh = fabsf(Normalizar_Angulo(h - hue_c[i]));
            if (dh < mejor) { mejor = dh; bi = (int8_t)i; }
        }
        if (bi >= 0 && mejor <= RGB_HUE_TOL && sat >= sat_min[bi]) res = COLOR_LETRA[bi];
    }
    tcs_ult_raw = res;
    return res;
}

static void Color_Limpiar_Historial(void) {
    for (uint8_t i = 0; i < 5U; i++) col_hist[i] = 'N';
    col_idx = 0;
    color_estable = 'N';
    color_detectado = 'N';
}

static char Color_Mayoria_N(uint8_t k, uint8_t minimo) {
    const char tipos[4] = {'R','B','G','Y'};
    for (uint8_t t = 0; t < 4; t++) {
        uint8_t c = 0;
        for (uint8_t j = 0; j < k; j++) {
            uint8_t idx = (uint8_t)((col_idx + 5U - 1U - j) % 5U);
            if (col_hist[idx] == tipos[t]) c++;
        }
        if (c >= minimo) return tipos[t];
    }
    return 'N';
}

static void Color_Aprender(void) {
    int8_t idx = -1;
    for (uint8_t i = 0; i < 4U; i++) if (COLOR_LETRA[i] == color_objetivo) idx = (int8_t)i;
    if (idx < 0 || !tcs_presente || tcs_muestras < 4U) {
        t_led_error_hasta = HAL_GetTick() + 800U;
        return;
    }
    float h = atan2f(tcs_hy, tcs_hx) * 57.29578f;
    if (h < 0.0f) h += 360.0f;
    hue_c[idx] = h;
    float sm = 0.55f * tcs_sat_f;
    if (sm < 0.08f) sm = 0.08f;
    if (sm > 0.35f) sm = 0.35f;
    sat_min[idx] = sm;
    Color_Limpiar_Historial();
    t_led_blanco_hasta = HAL_GetTick() + 500U;
}

// ============================================================================
// MPU6050 (Yaw en tiempo real + auto-ajuste ZUPT ampliado a 500 LSB)
// ============================================================================
uint8_t MPU6050_Init(void) {
    uint8_t check = 0, data, ok = 1;
    HAL_IWDG_Refresh(&hiwdg);
    if (HAL_I2C_Mem_Read(&hi2c1, MPU6050_ADDR, 0x75, 1, &check, 1, 20) != HAL_OK) return 0;
    if (check != 0x68 && check != 0x70 && check != 0x71 && check != 0x72) return 0;

    data = 0x80; if (HAL_I2C_Mem_Write(&hi2c1, MPU6050_ADDR, 0x6B, 1, &data, 1, 20) != HAL_OK) ok = 0;
    HAL_Delay(100); HAL_IWDG_Refresh(&hiwdg);
    data = 0x01; if (HAL_I2C_Mem_Write(&hi2c1, MPU6050_ADDR, 0x6B, 1, &data, 1, 20) != HAL_OK) ok = 0;
    HAL_Delay(10);
    data = 0x03; if (HAL_I2C_Mem_Write(&hi2c1, MPU6050_ADDR, 0x1A, 1, &data, 1, 20) != HAL_OK) ok = 0;
    data = 0x00; if (HAL_I2C_Mem_Write(&hi2c1, MPU6050_ADDR, 0x1B, 1, &data, 1, 20) != HAL_OK) ok = 0;
    return ok;
}

static HAL_StatusTypeDef MPU6050_LeerGyroZ(int16_t *gz_raw) {
    uint8_t b[6];
    HAL_StatusTypeDef st = HAL_I2C_Mem_Read(&hi2c1, MPU6050_ADDR, 0x43, 1, b, 6, 20);
    if (st == HAL_OK) *gz_raw = (int16_t)((b[4] << 8) | b[5]);
    return st;
}

void MPU6050_Calibrar(void) {
    int32_t suma = 0; int16_t raw; int validas = 0;
    uint32_t t_tel = HAL_GetTick();
    calibrando = 1;
    for (int i = 0; i < 400; i++) {
        HAL_IWDG_Refresh(&hiwdg);
        if (MPU6050_LeerGyroZ(&raw) == HAL_OK) { suma += raw; validas++; }
        if (i == 20 && validas == 0) break;
        HAL_Delay(5);
        if ((HAL_GetTick() - t_tel) >= 400U) {
            t_tel = HAL_GetTick();
            tiempo_ultimo_comando = t_tel;
            Telemetria_Enviar();
        }
    }
    calibrando = 0;
    if (validas >= 200) gyro_z_offset = (float)suma / (float)validas;
    else                mpu_ok = 0;
    yaw_actual = 0.0f;
}

void MPU6050_ActualizarYaw(void) {
    static uint8_t mpu_err_consec = 0;
    if (!mpu_ok) return;
    uint32_t ahora = HAL_GetTick();
    if ((ahora - ultimo_tiempo_imu) < MPU_PERIODO_MS) return;
    float dt = (float)(ahora - ultimo_tiempo_imu) / 1000.0f;
    ultimo_tiempo_imu = ahora;

    int16_t raw = 0;
    HAL_StatusTypeDef st = MPU6050_LeerGyroZ(&raw);
    I2C_Resultado(st);
    if (st == HAL_OK) {
        mpu_err_consec = 0;
        float diff = (float)raw - gyro_z_offset;
        if (dir_izq == 0 && dir_der == 0 && fabsf(diff) < 500.0f) {
            gyro_z_offset = 0.996f * gyro_z_offset + 0.004f * (float)raw;
            return;
        }
        float gz = diff / 131.0f;
        if (gz > -0.14f && gz < 0.14f) gz = 0.0f;
        yaw_actual += gz * dt;
    } else if (++mpu_err_consec >= 10) {
        mpu_ok = 0;
    }
}

// ============================================================================
// ODOMETRIA 2D CON DETECCION CONSERVADORA DE PATINAJE EN RUEDA DERECHA
// ============================================================================
static float enc_off = 0.0f;
static uint8_t mpu_prev = 0;

static float Rumbo_Enc_Raw(void) {
    int32_t si, sd;
    __disable_irq(); si = odo_izq; sd = odo_der; __enable_irq();
    return SIGNO_YAW * ((float)(si - sd) * 0.5f) * (90.0f / (float)TICKS_GIRO_90);
}

static float Rumbo(void) { return mpu_ok ? yaw_actual : (Rumbo_Enc_Raw() + enc_off); }
static void Rumbo_Cero(void) { yaw_actual = 0.0f; enc_off = -Rumbo_Enc_Raw(); }
static float Yaw_CCW(void) { return (-SIGNO_YAW) * Rumbo(); }

static void Pose_Cero(void) {
    __disable_irq(); odo_prev_i = odo_izq; odo_prev_d = odo_der; __enable_irq();
    pos_x = 0.0f; pos_y = 0.0f;
    yaw_prev_odo = Rumbo();
}

static void Registrar_Waypoint(float x, float y) {
    if (rec_fase == 1 && num_wp1 < MAX_WAYPOINTS)      { ruta_x[num_wp1] = x;  ruta_y[num_wp1] = y;  num_wp1++; }
    else if (rec_fase == 2 && num_wp2 < MAX_WAYPOINTS) { ruta2_x[num_wp2] = x; ruta2_y[num_wp2] = y; num_wp2++; }
}

void Odometria_Actualizar(void) {
    static uint8_t slip_confirm = 0;
    uint32_t ahora = HAL_GetTick();
    int32_t si, sd;
    __disable_irq(); si = odo_izq; sd = odo_der; __enable_irq();
    int32_t di = si - odo_prev_i, dd = sd - odo_prev_d;
    odo_prev_i = si; odo_prev_d = sd;

    if (mpu_prev && !mpu_ok) enc_off = yaw_actual - Rumbo_Enc_Raw();
    mpu_prev = mpu_ok;

    float r_act = Rumbo();
    float d_rumbo = Normalizar_Angulo(r_act - yaw_prev_odo);

    float ticks_avance = (float)(di + dd) * 0.5f;
    if (mpu_ok && dir_izq > 0 && dir_der > 0) {
        if ((dd - di) >= 4 && d_rumbo <= 0.4f) {
            if (++slip_confirm >= 3) {
                t_patinando_hasta = ahora + 120U;
                ticks_avance = (float)di;
                __disable_irq();
                if (enc_der > enc_izq) enc_der = enc_izq;
                __enable_irq();
            }
        } else {
            slip_confirm = 0;
        }
    } else {
        slip_confirm = 0;
    }
    patinando_der = (ahora < t_patinando_hasta) ? 1 : 0;

    float d   = ticks_avance / TICKS_POR_CM;
    float psi = (-SIGNO_YAW) * 0.5f * (r_act + yaw_prev_odo) * 0.0174533f;
    yaw_prev_odo = r_act;

    pos_x += d * cosf(psi);
    pos_y += d * sinf(psi);

    if (!modo_autonomo && (rec_fase == 1 || rec_fase == 2)) {
        uint8_t n = (rec_fase == 1) ? num_wp1 : num_wp2;
        if (n > 0 && n < (MAX_WAYPOINTS - 1)) {
            float lx = (rec_fase == 1) ? ruta_x[n - 1] : ruta2_x[n - 1];
            float ly = (rec_fase == 1) ? ruta_y[n - 1] : ruta2_y[n - 1];
            float d_seg = hypotf(pos_x - lx, pos_y - ly);
            float dyaw = fabsf(r_act - rumbo_seg);
            if (dyaw >= 20.0f) {
                if (d_seg >= 3.5f) Registrar_Waypoint(pos_x, pos_y);
                rumbo_seg = r_act;
            } else if (d_seg >= 25.0f) {
                Registrar_Waypoint(pos_x, pos_y);
                rumbo_seg = r_act;
            }
        }
    }
}

// ============================================================================
// LED RGB
// ============================================================================
void LED_RGB_Set(uint8_t r, uint8_t g, uint8_t b) {
    HAL_GPIO_WritePin(LED_R_PORT, LED_R_PIN, r ? LED_ON : LED_OFF);
    HAL_GPIO_WritePin(LED_G_PORT, LED_G_PIN, g ? LED_ON : LED_OFF);
    HAL_GPIO_WritePin(LED_B_PORT, LED_B_PIN, b ? LED_ON : LED_OFF);
}

void LED_RGB_Actualizar(void) {
    uint32_t ahora = HAL_GetTick();
    uint8_t pulso_rapido = ((ahora / 150U) % 2U);
    uint8_t pulso_lento  = ((ahora / 400U) % 2U);

    if (bat_baja) { LED_RGB_Set(pulso_rapido, 0, 0); return; }
    if (ahora < t_led_error_hasta) { LED_RGB_Set(1, 0, 0); return; }
    if (ahora < t_led_blanco_hasta) { LED_RGB_Set(0, pulso_rapido, 0); return; }
    if (ahora < t_led_deposito_hasta) { LED_RGB_Set(0, pulso_rapido, 0); return; }

    if (modo_autonomo) {
        if (paso_auto == AUTO_ESPERAR_COLOR) LED_RGB_Set(0, pulso_lento, 0);
        else LED_RGB_Set(0, 1, 0);
    } else {
        if ((ahora - tiempo_ultimo_comando) < 3000U) LED_RGB_Set(0, 0, 1);
        else LED_RGB_Set(0, 0, pulso_lento);
    }
}

// ============================================================================
// SENSORES ADC REALES (BATERIA EN PB0, SHARP IR EN PA1, TEMP MCU)
// ============================================================================
void Actualizar_Sensores(void) {
    static uint32_t t_bat_baja_inicio = 0;
    static uint8_t  adc_inicializado = 0;

    voltaje_pin_pb0 = ((float)adc_buffer[0] * 3.3f / 4095.0f);
    float v_bat_raw = voltaje_pin_pb0 * FACTOR_BATERIA;

    float volt_sharp = ((float)adc_buffer[1] * 3.3f / 4095.0f);
    float dist_cruda = 80.0f;
    if (volt_sharp >= 0.25f) {
        dist_cruda = 27.86f / (volt_sharp - 0.10f);
        if (dist_cruda > 80.0f) dist_cruda = 80.0f;
        if (dist_cruda < 7.0f)  dist_cruda = 7.0f;
    }

    float v_sense = ((float)adc_buffer[2] * 3.3f / 4095.0f);
    float temp_calc = ((1.43f - v_sense) / 0.0043f) + 25.0f;

    if (!adc_inicializado && (adc_buffer[0] > 0 || adc_buffer[1] > 0 || adc_buffer[2] > 0)) {
        voltaje_bateria = v_bat_raw;
        sharp_filtrado  = dist_cruda;
        if (temp_calc > -10.0f && temp_calc < 85.0f) temperatura_c = temp_calc;
        adc_inicializado = 1;
    } else {
        voltaje_bateria = (v_bat_raw * 0.2f) + (voltaje_bateria * 0.8f);
        sharp_filtrado  = (dist_cruda * 0.35f) + (sharp_filtrado * 0.65f);
        if (temp_calc > -10.0f && temp_calc < 85.0f) {
            temperatura_c = (temp_calc * 0.1f) + (temperatura_c * 0.9f);
        }
    }
    distancia_sharp_cm = sharp_filtrado;

    if (voltaje_bateria < VOLTAJE_MINIMO) {
        if (t_bat_baja_inicio == 0) t_bat_baja_inicio = HAL_GetTick();
        else if ((HAL_GetTick() - t_bat_baja_inicio) >= BAT_CONFIRMA_MS) bat_baja = 1;
    } else {
        t_bat_baja_inicio = 0;
        if (voltaje_bateria > (VOLTAJE_MINIMO + BAT_HISTERESIS_V)) bat_baja = 0;
    }
}

void Motores_Control(int32_t pwm_izq, int32_t pwm_der) {
    dir_izq = (pwm_izq > 0) ? 1 : ((pwm_izq < 0) ? -1 : 0);
    dir_der = (pwm_der > 0) ? 1 : ((pwm_der < 0) ? -1 : 0);
    HAL_GPIO_WritePin(GPIOB, MOTOR_STBY, GPIO_PIN_SET);

    if (pwm_izq > 0) { HAL_GPIO_WritePin(GPIOA, MOTOR_AIN1, GPIO_PIN_SET); HAL_GPIO_WritePin(GPIOA, MOTOR_AIN2, GPIO_PIN_RESET); }
    else if (pwm_izq < 0) { HAL_GPIO_WritePin(GPIOA, MOTOR_AIN1, GPIO_PIN_RESET); HAL_GPIO_WritePin(GPIOA, MOTOR_AIN2, GPIO_PIN_SET); pwm_izq = -pwm_izq; }
    else { HAL_GPIO_WritePin(GPIOA, MOTOR_AIN1, GPIO_PIN_RESET); HAL_GPIO_WritePin(GPIOA, MOTOR_AIN2, GPIO_PIN_RESET); }

    if (pwm_der > 0) { HAL_GPIO_WritePin(GPIOB, MOTOR_BIN1, GPIO_PIN_SET); HAL_GPIO_WritePin(GPIOB, MOTOR_BIN2, GPIO_PIN_RESET); }
    else if (pwm_der < 0) { HAL_GPIO_WritePin(GPIOB, MOTOR_BIN1, GPIO_PIN_RESET); HAL_GPIO_WritePin(GPIOB, MOTOR_BIN2, GPIO_PIN_SET); pwm_der = -pwm_der; }
    else { HAL_GPIO_WritePin(GPIOB, MOTOR_BIN1, GPIO_PIN_RESET); HAL_GPIO_WritePin(GPIOB, MOTOR_BIN2, GPIO_PIN_RESET); }

    if (pwm_izq > PWM_MAX) pwm_izq = PWM_MAX;
    if (pwm_der > PWM_MAX) pwm_der = PWM_MAX;
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, (uint32_t)pwm_izq);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, (uint32_t)pwm_der);
}

void Motores_Frenar(void) {
    dir_izq = 0; dir_der = 0;
    manual_obj_izq = 0; manual_obj_der = 0;
    manual_act_izq = 0; manual_act_der = 0;
    manual_vel_lin = 0;
    manual_recto_activo = 0;
    manual_dir_recto = 0;
    manual_err_int = 0.0f;
    HAL_GPIO_WritePin(GPIOB, MOTOR_STBY, GPIO_PIN_SET);
    HAL_GPIO_WritePin(GPIOA, MOTOR_AIN1, GPIO_PIN_SET); HAL_GPIO_WritePin(GPIOA, MOTOR_AIN2, GPIO_PIN_SET);
    HAL_GPIO_WritePin(GPIOB, MOTOR_BIN1, GPIO_PIN_SET); HAL_GPIO_WritePin(GPIOB, MOTOR_BIN2, GPIO_PIN_SET);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0); __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, 0);
}

static void Aplicar_Correccion_AntiPatinaje(int32_t vel_base, int32_t corr, int32_t *pwm_i, int32_t *pwm_d) {
    if (vel_base > 0 && corr > 0) {
        int32_t corr_i = (corr * 3) / 4;
        int32_t corr_d = patinando_der ? ((corr - corr_i) / 4) : (corr - corr_i);
        *pwm_i = vel_base - corr_i;
        *pwm_d = vel_base + corr_d;
    } else {
        *pwm_i = vel_base - corr;
        *pwm_d = vel_base + corr;
    }

    if (vel_base > 0) {
        if (*pwm_i < PWM_MIN) *pwm_i = PWM_MIN;
        if (*pwm_d < PWM_MIN) *pwm_d = PWM_MIN;
        if (*pwm_i > PWM_MAX) *pwm_i = PWM_MAX;
        if (*pwm_d > PWM_MAX) *pwm_d = PWM_MAX;
    } else if (vel_base < 0) {
        if (*pwm_i > -PWM_MIN) *pwm_i = -PWM_MIN;
        if (*pwm_d > -PWM_MIN) *pwm_d = -PWM_MIN;
        if (*pwm_i < -PWM_MAX) *pwm_i = -PWM_MAX;
        if (*pwm_d < -PWM_MAX) *pwm_d = -PWM_MAX;
    }
}

void Motores_Manual_Set(int32_t obj_izq, int32_t obj_der) {
    manual_obj_izq = obj_izq;
    manual_obj_der = obj_der;

    if (obj_izq == obj_der && obj_izq != 0) {
        int8_t dir_nueva = (obj_izq > 0) ? 1 : -1;
        if (!manual_recto_activo || manual_dir_recto != dir_nueva) {
            manual_recto_activo = 1;
            manual_dir_recto    = dir_nueva;
            rumbo_manual_obj    = Rumbo();
            manual_err_int      = 0.0f;
            manual_err_prev     = 0.0f;
            __disable_irq();
            manual_enc_i0 = odo_izq;
            manual_enc_d0 = odo_der;
            __enable_irq();
        }
    } else {
        manual_recto_activo = 0;
        manual_dir_recto    = 0;
        manual_err_int      = 0.0f;
    }
}

static int32_t Rampa_Motor(int32_t act, int32_t obj) {
    if (act == obj) return act;

    if ((act > 0 && obj < 0) || (act < 0 && obj > 0)) {
        if (act > 0) { act -= MANUAL_DECEL_STEP; if (act < PWM_MIN) act = 0; }
        else         { act += MANUAL_DECEL_STEP; if (act > -PWM_MIN) act = 0; }
        return act;
    }

    if (act == 0 && obj != 0) {
        return (obj > 0) ? PWM_MIN : -PWM_MIN;
    }

    if (obj == 0) {
        if (act > 0) { act -= MANUAL_DECEL_STEP; if (act < PWM_MIN) act = 0; }
        else         { act += MANUAL_DECEL_STEP; if (act > -PWM_MIN) act = 0; }
        return act;
    }

    if (act < obj) {
        int32_t paso = (obj > 0) ? MANUAL_ACCEL_STEP : MANUAL_DECEL_STEP;
        act += paso;
        if (act > obj) act = obj;
    } else {
        int32_t paso = (obj < 0) ? MANUAL_ACCEL_STEP : MANUAL_DECEL_STEP;
        act -= paso;
        if (act < obj) act = obj;
    }
    return act;
}

void Motores_Manual_Actualizar(void) {
    static uint32_t t_pid_prev = 0;
    uint32_t ahora = HAL_GetTick();
    float dt = (t_pid_prev == 0) ? 0.01f : (float)(ahora - t_pid_prev) / 1000.0f;
    t_pid_prev = ahora;
    if (dt < 0.002f) dt = 0.002f;
    if (dt > 0.05f)  dt = 0.05f;

    if ((ahora - tiempo_ultimo_comando) > MANUAL_TIMEOUT_MS) {
        manual_obj_izq = 0;
        manual_obj_der = 0;
        manual_recto_activo = 0;
        manual_dir_recto = 0;
        manual_err_int = 0.0f;
    }

    if (manual_recto_activo) {
        manual_vel_lin = Rampa_Motor(manual_vel_lin, manual_obj_izq);

        float err_deg = 0.0f;
        if (mpu_ok) {
            err_deg = Normalizar_Angulo(rumbo_manual_obj - Rumbo());
        } else {
            int32_t si, sd;
            __disable_irq(); si = odo_izq - manual_enc_i0; sd = odo_der - manual_enc_d0; __enable_irq();
            float rumbo_enc = SIGNO_YAW * ((float)(si - sd) * 0.5f) * (90.0f / (float)TICKS_GIRO_90);
            err_deg = Normalizar_Angulo(-rumbo_enc);
        }

        if (fabsf(err_deg) < 0.20f) err_deg = 0.0f;

        manual_err_int += err_deg * dt * KI_MANUAL_RUMBO;
        if (manual_err_int > 1000.0f)  manual_err_int = 1000.0f;
        if (manual_err_int < -1000.0f) manual_err_int = -1000.0f;

        float d_err = (err_deg - manual_err_prev) / dt;
        manual_err_prev = err_deg;

        int32_t sign = (manual_vel_lin >= 0) ? 1 : -1;
        int32_t corr = (int32_t)lroundf((KP_MANUAL_RUMBO * err_deg) + manual_err_int + (KD_MANUAL_RUMBO * d_err)) + (sign * TRIM_DIRECCION);
        if (corr > 1500)  corr = 1500;
        if (corr < -1500) corr = -1500;

        int32_t pwm_i = 0, pwm_d = 0;
        Aplicar_Correccion_AntiPatinaje(manual_vel_lin, corr, &pwm_i, &pwm_d);

        manual_act_izq = pwm_i;
        manual_act_der = pwm_d;
        Motores_Control(pwm_i, pwm_d);
        return;
    }

    manual_act_izq = Rampa_Motor(manual_act_izq, manual_obj_izq);
    manual_act_der = Rampa_Motor(manual_act_der, manual_obj_der);
    manual_vel_lin = (manual_act_izq + manual_act_der) / 2;

    if (manual_act_izq == 0 && manual_act_der == 0 && manual_obj_izq == 0 && manual_obj_der == 0) {
        Motores_Frenar();
    } else {
        Motores_Control(manual_act_izq, manual_act_der);
    }
}

// ============================================================================
// BRAZO SINCRONIZADO (MG90S 180) Y GARRA CONTINUA (SG90 360 - 2 TOQUES)
// ============================================================================
void Brazo_SetPosicion(uint8_t pos_arriba) {
    brazo_t_obj = pos_arriba ? 1.0f : 0.0f;
}

uint8_t Brazo_Listo(void) {
    return (fabsf(brazo_t - brazo_t_obj) < 0.001f) ? 1 : 0;
}

static uint32_t Garra_US_Pct(float p) {
    float us = (float)GARRA_US_CENTRO + (float)GARRA_SENTIDO * ((p - 47.5f) / 100.0f) * GARRA_GRADOS_TOTAL * GARRA_US_POR_GRADO + (float)GARRA_TRIM_US;
    if (us < (float)SERVO_US_MIN) us = (float)SERVO_US_MIN;
    if (us > (float)SERVO_US_MAX) us = (float)SERVO_US_MAX;
    return (uint32_t)us;
}

void Garra_Abrir(void)   { garra_pct_obj = GARRA_PCT_ABIERTA; }
void Garra_Cerrar(void)  { garra_pct_obj = GARRA_PCT_CERRADA; }
void Garra_Detener(void) {
    garra_pct_obj = garra_pct;
#if GARRA_POSICIONAL
    garra_pwm = (int16_t)Garra_US_Pct(garra_pct);
#else
    garra_pwm = GARRA_STOP;
#endif
}
uint8_t Garra_Lista(void) { return (fabsf(garra_pct - garra_pct_obj) < 1.5f) ? 1 : 0; }

static void Garra_Actualizar(void) {
    static uint32_t t_prev = 0;
    uint32_t ahora = HAL_GetTick();
    if (t_prev == 0) t_prev = ahora;
    float dt = (float)(ahora - t_prev) / 1000.0f;
    t_prev = ahora;
    if (dt > 0.1f) dt = 0.1f;

#if GARRA_POSICIONAL
    float paso = GARRA_VEL_PCT_S * dt;
    if (garra_pct < garra_pct_obj) { garra_pct += paso; if (garra_pct > garra_pct_obj) garra_pct = garra_pct_obj; }
    else if (garra_pct > garra_pct_obj) { garra_pct -= paso; if (garra_pct < garra_pct_obj) garra_pct = garra_pct_obj; }
    uint32_t us = Garra_US_Pct(garra_pct);
    garra_pwm = (int16_t)us;
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, us);
#else
    float err = garra_pct_obj - garra_pct;
    if (err > 1.0f || err < -1.0f) {
        float v = (err > 0.0f) ? 1.0f : -1.0f;
        uint32_t t_rec = (err > 0.0f) ? GARRA_T_ABRIR_MS : GARRA_T_CERRAR_MS;
        garra_pwm = (err > 0.0f) ? GARRA_ABRIR : GARRA_CERRAR;
        garra_pct += v * dt * ((GARRA_PCT_ABIERTA - GARRA_PCT_CERRADA) * 1000.0f / (float)t_rec);
        if ((v > 0.0f && garra_pct >= garra_pct_obj) || (v < 0.0f && garra_pct <= garra_pct_obj)) {
            garra_pct = garra_pct_obj;
            garra_pwm = GARRA_STOP;
        }
    } else {
        garra_pwm = GARRA_STOP;
    }
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, (uint32_t)garra_pwm);
#endif
}

void Brazo_Actualizar(void) {
    Garra_Actualizar();
    if ((HAL_GetTick() - t_brazo) < BRAZO_PERIODO_MS) return;
    t_brazo = HAL_GetTick();

    if (brazo_t < brazo_t_obj) {
        brazo_t += BRAZO_PASO_T;
        if (brazo_t > brazo_t_obj) brazo_t = brazo_t_obj;
    } else if (brazo_t > brazo_t_obj) {
        brazo_t -= BRAZO_PASO_T;
        if (brazo_t < brazo_t_obj) brazo_t = brazo_t_obj;
    }

    float t2 = brazo_t * brazo_t;
    float t3 = t2 * brazo_t;
    float t_suave = t3 * (10.0f - 15.0f * brazo_t + 6.0f * t2);

    hombro_act = (int16_t)lroundf((float)HOMBRO_RECOLECTAR + t_suave * (float)(HOMBRO_LLEVAR - HOMBRO_RECOLECTAR));
    codo_act   = (int16_t)lroundf((float)CODO_RECOLECTAR   + t_suave * (float)(CODO_LLEVAR   - CODO_RECOLECTAR));

    if (hombro_act < SERVO_US_MIN) hombro_act = SERVO_US_MIN;
    if (hombro_act > SERVO_US_MAX) hombro_act = SERVO_US_MAX;
    if (codo_act < SERVO_US_MIN)   codo_act = SERVO_US_MIN;
    if (codo_act > SERVO_US_MAX)   codo_act = SERVO_US_MAX;

    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, (uint32_t)hombro_act);
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, (uint32_t)codo_act);
}

// ============================================================================
// LOGICA AUTONOMA (IMU + ANTI-PATINAJE + PICO ESFERICO SHARP)
// ============================================================================
static float yaw_inicio_giro = 0.0f;

static void Registrar_Yaw_Rechazado(float yaw_deg) {
    if (num_rechazados < MAX_RECHAZADOS) {
        yaw_rechazados[num_rechazados++] = yaw_deg;
    } else {
        memmove(&yaw_rechazados[0], &yaw_rechazados[1], (MAX_RECHAZADOS - 1) * sizeof(float));
        yaw_rechazados[MAX_RECHAZADOS - 1] = yaw_deg;
    }
}

static uint8_t Es_Yaw_Rechazado(float yaw_deg) {
    for (uint8_t i = 0; i < num_rechazados; i++) {
        if (fabsf(Normalizar_Angulo(yaw_deg - yaw_rechazados[i])) < 14.0f) {
            return 1;
        }
    }
    return 0;
}

static void Cero_Encoders(void) {
    __disable_irq(); enc_izq = 0; enc_der = 0; __enable_irq();
    error_rumbo_int = 0.0f;
    yaw_inicio_giro = Rumbo();
}

static void Reset_Paso_Auto(PasoAutonomo_t siguiente) {
    Cero_Encoders();
    fase_aux = 0;
    nav_fase = 0;
    align_intentos = 0;
    obj_detectando = 0;
    obj_pasos_ancho = 0;
    dist_min_bola = 80.0f;
    nav_d_obst = 0.0f;
    t_obst_bloqueo = 0;
    t_paso_auto = HAL_GetTick();
    paso_auto = siguiente;
}

static uint8_t Avanzar_Recto_PI(float cm_objetivo, int32_t vel_base, float d_obst_cm) {
    int32_t ei, ed;
    __disable_irq(); ei = enc_izq; ed = enc_der; __enable_irq();

    int32_t ticks_meta = (int32_t)lroundf(cm_objetivo * TICKS_POR_CM);
    int32_t ticks_prom = patinando_der ? ei : ((ei + ed) / 2);
    int32_t ticks_rest = ticks_meta - ticks_prom;

    if (cm_objetivo >= 0.0f && ticks_rest <= 0) {
        t_obst_bloqueo = 0;
        Motores_Frenar();
        return 1;
    } else if (cm_objetivo < 0.0f && ticks_rest >= 0) {
        t_obst_bloqueo = 0;
        Motores_Frenar();
        return 1;
    }

    if (d_obst_cm > 0.0f && cm_objetivo > 0.0f && distancia_sharp_cm < d_obst_cm) {
        if (t_obst_bloqueo == 0) t_obst_bloqueo = HAL_GetTick();
        if ((HAL_GetTick() - t_obst_bloqueo) > 1800U) {
            Motores_Control(-VEL_AUTO_BUSQUEDA, -VEL_AUTO_BUSQUEDA);
            if ((HAL_GetTick() - t_obst_bloqueo) > 2150U) t_obst_bloqueo = 0;
        } else {
            Motores_Frenar();
        }
        return 0;
    }
    t_obst_bloqueo = 0;

    int32_t sign   = (cm_objetivo >= 0.0f) ? 1 : -1;
    int32_t vel_ef = sign * vel_base;

    int32_t ticks_rampa = (int32_t)lroundf(11.0f * TICKS_POR_CM);
    if (ticks_rampa > 0 && abs(ticks_rest) < ticks_rampa) {
        int32_t vel_min_rampa = 980;
        if (abs(vel_ef) > vel_min_rampa) {
            vel_ef = sign * (vel_min_rampa + ((abs(vel_ef) - vel_min_rampa) * abs(ticks_rest)) / ticks_rampa);
        }
    }

    float error_actual = mpu_ok ? Normalizar_Angulo(yaw_inicio_giro - Rumbo())
                                : (float)(ei - ed);
    error_rumbo_int += error_actual * 0.015f;
    if (error_rumbo_int > 75.0f)  error_rumbo_int = 75.0f;
    if (error_rumbo_int < -75.0f) error_rumbo_int = -75.0f;

    int32_t corr = (int32_t)lroundf((KP_RUMBO * error_actual) + (KI_RUMBO * error_rumbo_int)) + (sign * TRIM_DIRECCION);
    if (corr > 1350)  corr = 1350;
    if (corr < -1350) corr = -1350;

    int32_t pwm_i = 0, pwm_d = 0;
    Aplicar_Correccion_AntiPatinaje(vel_ef, corr, &pwm_i, &pwm_d);

    Motores_Control(pwm_i, pwm_d);
    return 0;
}

static uint8_t Girar_Grados_NB(int16_t grados) {
    if (grados == 0) { Motores_Frenar(); return 1; }
    int32_t ei, ed;
    __disable_irq(); ei = enc_izq; ed = enc_der; __enable_irq();

    int32_t ticks_meta = (abs(grados) * TICKS_GIRO_90) / 90;
    if (ticks_meta < 1) ticks_meta = 1;
    int32_t ticks_giro = (abs(ei) + abs(ed)) / 2;

    if (mpu_ok) {
        float yaw_obj = Normalizar_Angulo(yaw_inicio_giro + (SIGNO_YAW * (float)grados));
        float err_rest = Normalizar_Angulo(yaw_obj - Rumbo());
        float abs_err = fabsf(err_rest);

        if (abs_err <= YAW_ADELANTO_DEG || ticks_giro >= (ticks_meta * 3 + 8)) {
            Motores_Frenar();
            return 1;
        }

        int32_t pwm_g = VEL_AUTO_GIRO;
        if (abs_err < 24.0f) {
            pwm_g = (PWM_MIN + 200) + (int32_t)(((float)(VEL_AUTO_GIRO - (PWM_MIN + 200)) * abs_err) / 24.0f);
        }
        int8_t dir_g = ((SIGNO_YAW * err_rest) >= 0.0f) ? 1 : -1;
        if (dir_g > 0) Motores_Control(pwm_g, -pwm_g);
        else           Motores_Control(-pwm_g, pwm_g);
        return 0;
    } else {
        if (ticks_giro >= ticks_meta) { Motores_Frenar(); return 1; }
        if (grados > 0) Motores_Control(VEL_AUTO_GIRO, -VEL_AUTO_GIRO);
        else            Motores_Control(-VEL_AUTO_GIRO, VEL_AUTO_GIRO);
        return 0;
    }
}

static int16_t Calcular_Giro_Hacia_Rumbo(float rumbo_objetivo_deg) {
    float e = SIGNO_YAW * Normalizar_Angulo(rumbo_objetivo_deg - Rumbo());
    return (int16_t)lroundf(e);
}

static uint8_t Alinear_Rumbo(float rumbo_deg) {
    if (fase_aux == 1) {
        int16_t g = Calcular_Giro_Hacia_Rumbo(rumbo_deg);
        Cero_Encoders();
        if (abs(g) < 2) {
            align_intentos = 0;
            return 1;
        }
        if (align_intentos >= 2) {
            align_intentos = 0;
            if (abs(g) > 10) t_led_error_hasta = HAL_GetTick() + 400U;
            return 1;
        }
        ang_align = g;
        align_intentos++;
        fase_aux = 2;
    } else if (fase_aux == 2 && Girar_Grados_NB(ang_align)) {
        fase_aux = 1;
    }
    return 0;
}

static uint8_t Ir_A_Punto(float x, float y, int32_t vel, uint8_t ver_pelota) {
    float dx = x - pos_x, dy = y - pos_y;
    float dist_rem = hypotf(dx, dy);

    if (nav_fase == 0) {
        nav_dist = dist_rem;
        Cero_Encoders();
        if (nav_dist < 3.0f) return 1;
        float target_ccw = atan2f(dy, dx) * 57.29578f;
        float e = Normalizar_Angulo(target_ccw - Yaw_CCW());
        ang_nav = (int16_t)lroundf(-e);
        if (abs(ang_nav) < 2) {
            if (mpu_ok) yaw_inicio_giro = (-SIGNO_YAW) * target_ccw;
            nav_fase = 2;
        } else {
            nav_fase = 1;
        }
    } else if (nav_fase == 1) {
        if (Girar_Grados_NB(ang_nav)) {
            Cero_Encoders();
            float dx2 = x - pos_x, dy2 = y - pos_y;
            nav_dist = hypotf(dx2, dy2);
            if (nav_dist < 3.0f) { nav_fase = 0; return 1; }
            if (mpu_ok) yaw_inicio_giro = (-SIGNO_YAW) * (atan2f(dy2, dx2) * 57.29578f);
            nav_fase = 2;
        }
    } else {
        if (dist_rem < 3.0f) {
            Motores_Frenar();
            nav_fase = 0;
            return 1;
        }
        int32_t ei, ed;
        __disable_irq(); ei = enc_izq; ed = enc_der; __enable_irq();
        int32_t ticks_prom = patinando_der ? ei : ((ei + ed) / 2);
        int32_t ticks_meta = (int32_t)(nav_dist * TICKS_POR_CM);
        if (Avanzar_Recto_PI(nav_dist, vel, nav_d_obst)) { nav_fase = 0; return 1; }
        if (ver_pelota && ticks_prom >= (ticks_meta * 3) / 4 && distancia_sharp_cm < DIST_OBSTACULO_CM) {
            Motores_Frenar(); nav_fase = 0; return 1;
        }
    }
    return 0;
}

void Ejecutar_Modo_Autonomo(void) {
    uint32_t ahora = HAL_GetTick();
    if (bat_baja) {
        Motores_Frenar(); Garra_Detener(); Brazo_SetPosicion(1);
        color_confirmado = 0; color_objetivo = 'N';
        modo_autonomo = 0;
        return;
    }

    if (paso_auto == AUTO_ESPERAR_COLOR) {
        Motores_Frenar();
        Brazo_SetPosicion(1);
        t_paso_auto = ahora;
        if (color_confirmado && (color_objetivo == 'R' || color_objetivo == 'B' || color_objetivo == 'G' || color_objetivo == 'Y')) {
            intentos_captura = 0;
            num_rechazados = 0;

            float d_home   = hypotf(pos_x, pos_y);
            float d_search = hypotf(pos_x - search_x, pos_y - search_y);
            float d_drop   = hypotf(pos_x - drop_x, pos_y - drop_y);
            if (d_search < DIST_INICIO_SEARCH_CM) {
                retornando_desde_drop = 0;
                wp_idx = num_wp1;
            } else if (d_drop < d_home) {
                retornando_desde_drop = 1;
                wp_idx = (num_wp2 >= 2) ? (uint8_t)(num_wp2 - 2) : 0;
            } else {
                retornando_desde_drop = 0;
                wp_idx = (num_wp1 > 1) ? 1 : 0;
            }
            t_inicio_ronda = ahora;
            ronda_s = 0;
            Reset_Paso_Auto(AUTO_IR_SEARCH_POINT);
        }
        return;
    }

    {
        uint32_t s = (ahora - t_inicio_ronda) / 1000U;
        ronda_s = (s > 180U) ? 180U : s;
    }
    if ((ahora - t_inicio_ronda) >= TIMEOUT_RONDA_MS) {
        ronda_s = 180U;
        Motores_Frenar(); Garra_Detener(); Brazo_SetPosicion(1);
        color_confirmado = 0; color_objetivo = 'N';
        modo_autonomo = 0;
        return;
    }

    uint32_t lim = TIMEOUT_ESTADO_MS;
    if (paso_auto == AUTO_SONDEO_EJE)           lim = TIMEOUT_BUSCAR_MS;
    else if (paso_auto == AUTO_VOLVER_HOME)     lim = TIMEOUT_RETORNO_MS;
    else if (paso_auto == AUTO_CAPTURAR_BOLA)   lim = TIMEOUT_CAPTURA_MS;
    if ((ahora - t_paso_auto) > lim) {
        Motores_Frenar();
        if (++timeouts_ronda > 3U) {
            Garra_Detener(); Brazo_SetPosicion(1);
            color_confirmado = 0; color_objetivo = 'N';
            modo_autonomo = 0;
            return;
        }
        switch (paso_auto) {
            case AUTO_ACERCANDO_BOLA:
            case AUTO_VERIFICAR_COLOR:
            case AUTO_CAPTURAR_BOLA:
                Registrar_Yaw_Rechazado(Rumbo());
                Garra_Cerrar(); Brazo_SetPosicion(1);
                fase_sondeo = 0; sondeo_barrido_init = 1; t_sondeo_pausa = ahora;
                Reset_Paso_Auto(AUTO_SONDEO_EJE);
                break;
            case AUTO_SONDEO_EJE:
                wp_idx = (num_wp1 >= 2) ? (uint8_t)(num_wp1 - 2) : 0;
                Reset_Paso_Auto(AUTO_VOLVER_HOME);
                break;
            default:
                Reset_Paso_Auto(paso_auto);
                break;
        }
        return;
    }

    switch (paso_auto) {
        case AUTO_IR_SEARCH_POINT:
            Brazo_SetPosicion(1);
            Garra_Cerrar();
            if (fase_aux == 0) {
                if (!retornando_desde_drop) {
                    if (wp_idx < num_wp1) {
                        uint8_t ultimo = (wp_idx == (num_wp1 - 1)) ? 1 : 0;
                        if (Ir_A_Punto(ruta_x[wp_idx], ruta_y[wp_idx], VEL_AUTO_CRUCERO, ultimo)) {
                            wp_idx++;
                            t_paso_auto = ahora;
                        }
                    } else {
                        fase_aux = 1;
                    }
                } else {
                    if (num_wp2 > 0 && Ir_A_Punto(ruta2_x[wp_idx], ruta2_y[wp_idx], VEL_AUTO_CRUCERO, (wp_idx == 0) ? 1 : 0)) {
                        t_paso_auto = ahora;
                        if (wp_idx == 0) fase_aux = 1;
                        else             wp_idx--;
                    } else if (num_wp2 == 0) {
                        fase_aux = 1;
                    }
                }
            } else if (Alinear_Rumbo(search_yaw)) {
                pasos_sondeo = 0;
                sondeo_barrido_init = 0;
                fase_sondeo = 0;
                t_sondeo_pausa = ahora;
                Reset_Paso_Auto(AUTO_SONDEO_EJE);
            }
            break;

        case AUTO_SONDEO_EJE:
            if (!sondeo_barrido_init) {
                if (fase_sondeo == 0) {
                    int16_t g = Calcular_Giro_Hacia_Rumbo(Normalizar_Angulo(search_yaw - (SIGNO_YAW * ANGULO_INICIO_BARRIDO)));
                    Cero_Encoders();
                    if (abs(g) < 3) {
                        sondeo_barrido_init = 1;
                        fase_sondeo = 0;
                        t_sondeo_pausa = ahora;
                    } else {
                        ang_align = g;
                        fase_sondeo = 1;
                    }
                } else if (Girar_Grados_NB(ang_align)) {
                    sondeo_barrido_init = 1;
                    fase_sondeo = 0;
                    t_sondeo_pausa = ahora;
                }
                break;
            }

            if (pasos_sondeo > (MAX_PASOS_SONDEO + 20U)) {
                Motores_Frenar();
                obj_detectando = 0;
                obj_pasos_ancho = 0;
                wp_idx = (num_wp1 >= 2) ? (uint8_t)(num_wp1 - 2) : 0;
                Reset_Paso_Auto(AUTO_VOLVER_HOME);
                break;
            }

            if (fase_sondeo == 0) {
                Motores_Frenar();
                if ((ahora - t_sondeo_pausa) >= 160U) {
                    float d = distancia_sharp_cm;
                    float y = Rumbo();
                    uint8_t candidato = (d >= DIST_DETECCION_MIN && d <= DIST_DETECCION_MAX && !Es_Yaw_Rechazado(y)) ? 1 : 0;

                    if (!obj_detectando) {
                        if (candidato) {
                            obj_detectando  = 1;
                            obj_pasos_ancho = 0;
                            dist_min_bola   = d;
                            yaw_min_1       = y;
                            yaw_min_2       = y;
                            Cero_Encoders();
                            fase_sondeo = 1;
                        } else if (pasos_sondeo >= MAX_PASOS_SONDEO) {
                            Motores_Frenar();
                            wp_idx = (num_wp1 >= 2) ? (uint8_t)(num_wp1 - 2) : 0;
                            Reset_Paso_Auto(AUTO_VOLVER_HOME);
                        } else {
                            Cero_Encoders();
                            fase_sondeo = 1;
                        }
                    } else {
                        if (candidato && d <= (dist_min_bola + 1.8f) && obj_pasos_ancho < 8) {
                            if (d < (dist_min_bola - 0.30f)) {
                                obj_pasos_ancho = 0;
                                dist_min_bola   = d;
                                yaw_min_1       = y;
                                yaw_min_2       = y;
                            } else if (fabsf(d - dist_min_bola) <= 0.30f) {
                                obj_pasos_ancho++;
                                yaw_min_2 = y;
                                if (d < dist_min_bola) dist_min_bola = d;
                            } else {
                                obj_pasos_ancho++;
                            }
                            Cero_Encoders();
                            fase_sondeo = 1;
                        } else if (obj_pasos_ancho >= 8) {
                            Registrar_Yaw_Rechazado(Normalizar_Angulo(yaw_min_1 + 0.5f * Normalizar_Angulo(yaw_min_2 - yaw_min_1)));
                            obj_detectando  = 0;
                            obj_pasos_ancho = 0;
                            Cero_Encoders();
                            fase_sondeo = 1;
                        } else {
                            float delta_pico = Normalizar_Angulo(yaw_min_2 - yaw_min_1);
                            yaw_bola_detectada  = Normalizar_Angulo(yaw_min_1 + (0.5f * delta_pico));
                            dist_bola_detectada = dist_min_bola;
                            obj_detectando  = 0;
                            obj_pasos_ancho = 0;
                            Reset_Paso_Auto(AUTO_ACERCANDO_BOLA);
                        }
                    }
                }
            } else {
                int16_t paso_deg = obj_detectando ? PASO_FINO_SONDEO_DEG : PASO_SONDEO_DEG;
                if (Girar_Grados_NB(paso_deg)) {
                    pasos_sondeo++;
                    fase_sondeo = 0;
                    t_sondeo_pausa = ahora;
                }
            }
            break;

        case AUTO_ACERCANDO_BOLA:
            Brazo_SetPosicion(1);
            if (fase_aux == 0) {
                int16_t g = Calcular_Giro_Hacia_Rumbo(yaw_bola_detectada);
                Cero_Encoders();
                if (abs(g) < 2) {
                    align_intentos = 0;
                    fase_aux = 2;
                } else if (align_intentos >= 2) {
                    align_intentos = 0;
                    if (abs(g) > 10) t_led_error_hasta = ahora + 400U;
                    fase_aux = 2;
                } else {
                    ang_align = g;
                    align_intentos++;
                    fase_aux = 1;
                }
            } else if (fase_aux == 1) {
                if (Girar_Grados_NB(ang_align)) {
                    fase_aux = 0;
                }
            } else if (fase_aux == 2) {
                float d_max_avance = (dist_bola_detectada - SHARP_APPROACH_RGB_CM) + 6.0f;
                if (d_max_avance < 3.0f) d_max_avance = 3.0f;
                if (distancia_sharp_cm <= SHARP_APPROACH_RGB_CM) {
                    Motores_Frenar();
                    Cero_Encoders();
                    fase_aux = 3;
                } else if (Avanzar_Recto_PI(d_max_avance, VEL_AUTO_FINA, 0.0f)) {
                    Cero_Encoders();
                    fase_aux = 4;
                }
            } else if (fase_aux == 3) {
                float d_actual = (distancia_sharp_cm <= (SHARP_APPROACH_RGB_CM + 1.5f)) ? distancia_sharp_cm : SHARP_APPROACH_RGB_CM;
                float d_a_rgb = d_actual - DIST_LECTURA_RGB_CM;
                if (d_a_rgb < 1.5f) d_a_rgb = 1.5f;
                if (Avanzar_Recto_PI(d_a_rgb, VEL_AUTO_FINA, 0.0f)) {
                    micro_avance_rgb = 0;
                    Color_Limpiar_Historial();
                    t_fase = ahora;
                    Reset_Paso_Auto(AUTO_VERIFICAR_COLOR);
                }
            } else {
                if (Girar_Grados_NB(PASO_SONDEO_DEG * 2)) {
                    pasos_sondeo += 2;
                    sondeo_barrido_init = 1;
                    fase_sondeo = 0; t_sondeo_pausa = ahora;
                    Reset_Paso_Auto(AUTO_SONDEO_EJE);
                }
            }
            break;

        case AUTO_VERIFICAR_COLOR:
            if (fase_aux == 0) {
                Motores_Frenar();
                if ((ahora - t_fase) >= 420U) {
                    if (!rgb_ok || color_estable == color_objetivo) {
                        t_led_blanco_hasta = ahora + 300U;
                        Reset_Paso_Auto(AUTO_CAPTURAR_BOLA);
                    } else if (color_estable == 'N' && !micro_avance_rgb) {
                        micro_avance_rgb = 1;
                        Cero_Encoders();
                        fase_aux = 3;
                    } else {
                        Registrar_Yaw_Rechazado(yaw_bola_detectada);
                        Cero_Encoders();
                        fase_aux = 1;
                    }
                }
            } else if (fase_aux == 1) {
                if (Avanzar_Recto_PI(-BACKUP_REJECT_CM, VEL_AUTO_FINA, 0.0f)) {
                    nav_fase = 0;
                    fase_aux = 2;
                }
            } else if (fase_aux == 2) {
                if (Ir_A_Punto(search_x, search_y, VEL_AUTO_FINA, 0)) {
                    Cero_Encoders();
                    fase_aux = 4;
                }
            } else if (fase_aux == 3) {
                if (Avanzar_Recto_PI(MICRO_ADVANCE_RGB_CM, VEL_AUTO_FINA, 0.0f)) {
                    Color_Limpiar_Historial();
                    t_fase = ahora;
                    fase_aux = 0;
                }
            } else {
                if (Girar_Grados_NB(PASO_SONDEO_DEG * 2)) {
                    pasos_sondeo += 2;
                    sondeo_barrido_init = 1;
                    fase_sondeo = 0; t_sondeo_pausa = ahora;
                    Reset_Paso_Auto(AUTO_SONDEO_EJE);
                }
            }
            break;

        case AUTO_CAPTURAR_BOLA:
            if (fase_aux == 0) {
                float d_retro = BACKUP_BEFORE_LOWER_CM + (micro_avance_rgb ? MICRO_ADVANCE_RGB_CM : 0.0f);
                if (Avanzar_Recto_PI(-d_retro, VEL_AUTO_FINA, 0.0f)) {
                    fase_aux = 1;
                }
            } else if (fase_aux == 1) {
                Brazo_SetPosicion(0);
                Garra_Abrir();
                if (Brazo_Listo() && Garra_Lista()) {
                    Cero_Encoders();
                    fase_aux = 2;
                }
            } else if (fase_aux == 2) {
                if (Avanzar_Recto_PI(ADVANCE_AFTER_EXTEND_CM, VEL_AUTO_FINA, 0.0f)) {
                    fase_aux = 3;
                }
            } else if (fase_aux == 3) {
                Garra_Cerrar();
                if (Garra_Lista()) {
                    t_fase = ahora;
                    fase_aux = 4;
                }
            } else if (fase_aux == 4) {
                if ((ahora - t_fase) >= 450U) {
                    Brazo_SetPosicion(1);
                    if (Brazo_Listo()) {
                        t_fase = ahora;
                        fase_aux = 5;
                    }
                }
            } else if (fase_aux == 5) {
                if ((ahora - t_fase) >= 400U) {
                    uint8_t sharp_libre     = (distancia_sharp_cm > 16.0f) ? 1 : 0;
                    uint8_t color_despejado = (!rgb_ok || color_estable == 'N') ? 1 : 0;

                    if (sharp_libre && color_despejado) {
                        pelotas_recolectadas++;
                        intentos_captura = 0;
                        t_led_blanco_hasta = ahora + 300U;
                        Reset_Paso_Auto(AUTO_VOLVER_SEARCH_POINT);
                    } else if (intentos_captura < 1) {
                        intentos_captura++;
                        dist_bola_detectada = (distancia_sharp_cm <= DIST_DETECCION_MAX) ? distancia_sharp_cm : 11.0f;
                        yaw_bola_detectada  = Rumbo();
                        Reset_Paso_Auto(AUTO_ACERCANDO_BOLA);
                    } else {
                        intentos_captura = 0;
                        Registrar_Yaw_Rechazado(yaw_bola_detectada);
                        fase_aux = 6;
                    }
                }
            } else if (fase_aux == 6) {
                Brazo_SetPosicion(0);
                if (Brazo_Listo()) {
                    Garra_Abrir();
                    if (Garra_Lista()) {
                        Cero_Encoders();
                        fase_aux = 7;
                    }
                }
            } else if (fase_aux == 7) {
                if (Avanzar_Recto_PI(-12.0f, VEL_AUTO_FINA, 0.0f)) {
                    Garra_Cerrar();
                    Brazo_SetPosicion(1);
                    if (Brazo_Listo()) {
                        nav_fase = 0;
                        fase_aux = 8;
                    }
                }
            } else if (fase_aux == 8) {
                if (Ir_A_Punto(search_x, search_y, VEL_AUTO_FINA, 0)) {
                    Cero_Encoders();
                    fase_aux = 9;
                }
            } else {
                if (Girar_Grados_NB(PASO_SONDEO_DEG * 2)) {
                    pasos_sondeo += 2;
                    sondeo_barrido_init = 1;
                    fase_sondeo = 0; t_sondeo_pausa = ahora;
                    Reset_Paso_Auto(AUTO_SONDEO_EJE);
                }
            }
            break;

        case AUTO_VOLVER_SEARCH_POINT:
            if (Ir_A_Punto(search_x, search_y, VEL_AUTO_CRUCERO, 0)) {
                wp_idx = (num_wp2 > 1) ? 1 : 0;
                Reset_Paso_Auto(AUTO_IR_DROP_POINT);
            }
            break;

        case AUTO_IR_DROP_POINT:
            if (fase_aux == 0) {
                if (wp_idx < num_wp2) {
                    nav_d_obst = 0.0f;
                    if (Ir_A_Punto(ruta2_x[wp_idx], ruta2_y[wp_idx], VEL_AUTO_CRUCERO, 0)) {
                        wp_idx++;
                        t_paso_auto = ahora;
                    }
                } else {
                    fase_aux = 1;
                }
            } else if (Alinear_Rumbo(drop_yaw)) {
                Reset_Paso_Auto(AUTO_DEPOSITAR);
            }
            break;

        case AUTO_DEPOSITAR:
            if (fase_aux == 0) {
                Brazo_SetPosicion(DEPOSITAR_BRAZO_ARRIBA);
                if (Brazo_Listo()) {
                    Garra_Abrir();
                    t_fase = ahora;
                    fase_aux = 1;
                }
            } else if (fase_aux == 1) {
                if (Garra_Lista() && (ahora - t_fase) >= 350U) {
                    Brazo_SetPosicion(1);
                    if (Brazo_Listo()) {
                        Garra_Cerrar();
                        pelotas_depositadas++;
                        t_led_deposito_hasta = ahora + 800U;
                        retornando_desde_drop = 1;
                        wp_idx = (num_wp2 >= 2) ? (uint8_t)(num_wp2 - 2) : 0;
                        Reset_Paso_Auto(AUTO_IR_SEARCH_POINT);
                    }
                }
            }
            break;

        case AUTO_VOLVER_HOME:
            if (fase_aux == 0) {
                if (num_wp1 > 0 && Ir_A_Punto(ruta_x[wp_idx], ruta_y[wp_idx], VEL_AUTO_CRUCERO, 0)) {
                    t_paso_auto = ahora;
                    if (wp_idx == 0) fase_aux = 1;
                    else             wp_idx--;
                } else if (num_wp1 == 0) {
                    fase_aux = 1;
                }
            } else if (Alinear_Rumbo(0.0f)) {
                Motores_Frenar();
                color_confirmado = 0; color_objetivo = 'N';
                modo_autonomo = 0;
            }
            break;

        default:
            break;
    }
}
/* USER CODE END 0 */

int main(void)
{
  /* USER CODE BEGIN 1 */
  if (__HAL_RCC_GET_FLAG(RCC_FLAG_IWDGRST))      strcpy(rst_causa, "IWDG");
  else if (__HAL_RCC_GET_FLAG(RCC_FLAG_PORRST))  strcpy(rst_causa, "POR");
  else if (__HAL_RCC_GET_FLAG(RCC_FLAG_SFTRST))  strcpy(rst_causa, "SOFT");
  else                                           strcpy(rst_causa, "PIN");
  __HAL_RCC_CLEAR_RESET_FLAGS();
  /* USER CODE END 1 */

  HAL_Init();
  SystemClock_Config();
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_ADC1_Init();
  MX_I2C1_Init();
  MX_TIM1_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_USART2_UART_Init();
  MX_IWDG_Init();

  /* USER CODE BEGIN 2 */
  __HAL_RCC_AFIO_CLK_ENABLE();
  __HAL_RCC_TIM1_CLK_ENABLE(); __HAL_RCC_TIM2_CLK_ENABLE(); __HAL_RCC_TIM3_CLK_ENABLE();

  __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, GARRA_POSICIONAL ? Garra_US_Pct(garra_pct) : GARRA_STOP);
  __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, hombro_act);
  __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, codo_act);

  GPIO_InitTypeDef g = {0};
  g.Mode = GPIO_MODE_AF_PP; g.Speed = GPIO_SPEED_FREQ_HIGH; g.Pull = GPIO_NOPULL;
  g.Pin = GPIO_PIN_8 | GPIO_PIN_9; HAL_GPIO_Init(GPIOA, &g);
  g.Pin = GPIO_PIN_6 | GPIO_PIN_7; HAL_GPIO_Init(GPIOA, &g);
  g.Pin = GPIO_PIN_0;              HAL_GPIO_Init(GPIOA, &g);

  __HAL_TIM_SET_AUTORELOAD(&htim1, 3599);
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1); HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);

  __HAL_TIM_SET_AUTORELOAD(&htim2, 19999);
  __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, GARRA_POSICIONAL ? Garra_US_Pct(garra_pct) : GARRA_STOP);
  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1);

  __HAL_TIM_SET_AUTORELOAD(&htim3, 19999);
  __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, hombro_act);
  __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, codo_act);
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1); HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_2);

  HAL_UART_Receive_IT(&huart2, &rx_byte, 1);

  if (hdma_adc1.Instance != NULL) {
      hdma_adc1.Init.Mode = DMA_CIRCULAR;
      HAL_DMA_Init(&hdma_adc1);
  }
  HAL_ADCEx_Calibration_Start(&hadc1);
  HAL_ADC_Start_DMA(&hadc1, (uint32_t*)adc_buffer, 3);
  HAL_Delay(15);
  Actualizar_Sensores();

  Motores_Frenar();
  tiempo_ultimo_comando = HAL_GetTick();

  HAL_IWDG_Refresh(&hiwdg);
  I2C1_Recuperar();
  if (HAL_I2C_IsDeviceReady(&hi2c1, OLED_ADDR, 2, 20) == HAL_OK) {
      oled_ok = 1; OLED_Init(); OLED_DrawBitmap(48, 0, cat_frame1, 32, 32);
  }
  oled_reinit_pend = 0;
  rgb_reinit_pend = 0;
  t_oled_reinit = 0;
  rgb_ok = TCS34725_Init();

  mpu_ok = MPU6050_Init();
  if (mpu_ok) { MPU6050_Calibrar(); }
  ultimo_tiempo_imu = HAL_GetTick();

  rx_head = rx_tail = 0;
  char buf[22];
  uint32_t ultimo_tiempo_oled = 0, t_cat = 0, t_rgb = 0, t_oled_cfg = HAL_GetTick();
  uint8_t  cat_f = 0, oled_linea = 0;
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    HAL_IWDG_Refresh(&hiwdg);
    Actualizar_Sensores();
    LED_RGB_Actualizar();
    MPU6050_ActualizarYaw();
    Odometria_Actualizar();

    if (uart_rearm_pend) {
        uart_rearm_pend = 0;
        __HAL_UART_CLEAR_OREFLAG(&huart2);
        if (HAL_UART_Receive_IT(&huart2, &rx_byte, 1) != HAL_OK) {
            uart_rearm_pend = 1;
        }
    }

    if ((HAL_GetTick() - t_rgb) >= 50U) {
        uint8_t nueva = 0;
        t_rgb = HAL_GetTick();
        char c_leido = TCS34725_LeerColor(&nueva);
        if (nueva) {
            col_hist[col_idx] = c_leido;
            col_idx = (col_idx + 1U) % 5U;
            color_estable   = Color_Mayoria_N(5, 3);
            color_detectado = Color_Mayoria_N(3, 2);
        }
    }

    while (rx_tail != rx_head) {
        Control_Comandos(rx_ring[rx_tail]);
        rx_tail = (rx_tail + 1) % RX_BUF_SIZE;
    }

    if (modo_autonomo) {
        Ejecutar_Modo_Autonomo();
    } else {
        Motores_Manual_Actualizar();
    }

    Brazo_Actualizar();

    if ((HAL_GetTick() - t_telem) >= TELEM_PERIODO_MS) {
        t_telem = HAL_GetTick();
        Telemetria_Enviar();
    }

    if (oled_ok) {
        uint32_t now = HAL_GetTick();

        if (oled_reinit_pend && (t_oled_reinit == 0 || (now - t_oled_reinit) >= OLED_RETRY_MS)) {
            oled_reinit_pend = 0;
            t_oled_reinit = now;
            OLED_Init_Internal(0);
            t_cat = 0;
        } else if (!oled_reinit_pend && (now - t_oled_cfg) >= OLED_CFG_MS) {
            t_oled_cfg = now;
            OLED_Resync();
        } else if (!oled_reinit_pend && (now - ultimo_tiempo_oled) >= 40U) {
            ultimo_tiempo_oled = now;
            int vb_x10 = (int)lroundf(voltaje_bateria * 10.0f);
            int vb_e   = vb_x10 / 10;
            int vb_d   = abs(vb_x10 % 10);
            char cmd_vis = (ultimo_byte >= 32 && ultimo_byte <= 126) ? (char)ultimo_byte : '-';

            int pr = (int)tcs_r; if (pr > 99) pr = 99;
            int pg = (int)tcs_g; if (pg > 99) pg = 99;
            int pb = (int)tcs_b; if (pb > 99) pb = 99;
            char c_vis = rgb_ok ? color_detectado : '?';
            int hue_i = (int)tcs_hue; if (hue_i > 359) hue_i = 359;
            int sat_i = (int)(tcs_sat * 100.0f); if (sat_i > 99) sat_i = 99;
            unsigned fondo = (tcs_base_c < 0.0f) ? 0U : (unsigned)((tcs_base_c > 9999.0f) ? 9999.0f : tcs_base_c);
            int d_cm = (int)lroundf(distancia_sharp_cm);
            int y_deg = (int)Normalizar_Angulo(Rumbo());

            switch (oled_linea) {
                case 0: snprintf(buf, sizeof(buf), "RGB:%c %02d/%02d/%02d H%03d", c_vis, pr, pg, pb, hue_i);                  OLED_Linea(4, buf); break;
                case 1: snprintf(buf, sizeof(buf), "C%5u F%4u L%u S%02d", (unsigned)tcs_c, fondo, (unsigned)tcs_nivel, sat_i); OLED_Linea(5, buf); break;
                case 2: snprintf(buf, sizeof(buf), "B:%2d.%dV D:%2dcm Y:%4d", vb_e, vb_d, d_cm, y_deg);                        OLED_Linea(6, buf); break;
                case 3: snprintf(buf, sizeof(buf), "M%u P%u X%d Y%d %c", (unsigned)modo_autonomo, (unsigned)paso_auto, (int)roundf(pos_x), (int)roundf(pos_y), cmd_vis); OLED_Linea(7, buf); break;
            }
            oled_linea = (oled_linea + 1U) & 0x03U;
        } else if (!oled_reinit_pend && (now - t_cat) >= 350U) {
            t_cat = now;
            cat_f ^= 1;
            OLED_DrawBitmap(48, 0, cat_f ? cat_frame2 : cat_frame1, 32, 32);
        }
    }
    HAL_Delay(5);
  }
  /* USER CODE END 3 */
}

// ============================================================================
// CONFIGURACION DE PERIFERICOS
// ============================================================================
void SystemClock_Config(void) {
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_LSI|RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.LSIState = RCC_LSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) Error_Handler();

  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK|RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;
  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK) Error_Handler();

  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_ADC;
  PeriphClkInit.AdcClockSelection = RCC_ADCPCLK2_DIV6;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK) Error_Handler();
}

static void MX_ADC1_Init(void) {
  ADC_ChannelConfTypeDef sConfig = {0};
  hadc1.Instance = ADC1; hadc1.Init.ScanConvMode = ADC_SCAN_ENABLE; hadc1.Init.ContinuousConvMode = ENABLE;
  hadc1.Init.DiscontinuousConvMode = DISABLE; hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT; hadc1.Init.NbrOfConversion = 3;
  if (HAL_ADC_Init(&hadc1) != HAL_OK) Error_Handler();
  sConfig.Channel = ADC_CHANNEL_8; sConfig.Rank = ADC_REGULAR_RANK_1; sConfig.SamplingTime = ADC_SAMPLETIME_239CYCLES_5;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK) Error_Handler();
  sConfig.Channel = ADC_CHANNEL_1; sConfig.Rank = ADC_REGULAR_RANK_2;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK) Error_Handler();
  sConfig.Channel = ADC_CHANNEL_TEMPSENSOR; sConfig.Rank = ADC_REGULAR_RANK_3;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK) Error_Handler();
}

static void MX_I2C1_Init(void) {
  hi2c1.Instance = I2C1; hi2c1.Init.ClockSpeed = I2C_VELOCIDAD; hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c1.Init.OwnAddress1 = 0; hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE; hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE; hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK) Error_Handler();
}

static void MX_IWDG_Init(void) {
  hiwdg.Instance = IWDG; hiwdg.Init.Prescaler = IWDG_PRESCALER_32; hiwdg.Init.Reload = 2500;
  if (HAL_IWDG_Init(&hiwdg) != HAL_OK) Error_Handler();
}

static void MX_TIM1_Init(void) {
  TIM_ClockConfigTypeDef sClockSourceConfig = {0}; TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0}; TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0};
  htim1.Instance = TIM1; htim1.Init.Prescaler = 0; htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 3599; htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0; htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim1) != HAL_OK) Error_Handler();
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim1, &sClockSourceConfig) != HAL_OK) Error_Handler();
  if (HAL_TIM_PWM_Init(&htim1) != HAL_OK) Error_Handler();
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET; sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK) Error_Handler();
  sConfigOC.OCMode = TIM_OCMODE_PWM1; sConfigOC.Pulse = 0; sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCNPolarity = TIM_OCNPOLARITY_HIGH; sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  sConfigOC.OCIdleState = TIM_OCIDLESTATE_RESET; sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_1) != HAL_OK) Error_Handler();
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_2) != HAL_OK) Error_Handler();
  sBreakDeadTimeConfig.OffStateRunMode = TIM_OSSR_ENABLE; sBreakDeadTimeConfig.OffStateIDLEMode = TIM_OSSI_DISABLE;
  sBreakDeadTimeConfig.LockLevel = TIM_LOCKLEVEL_OFF; sBreakDeadTimeConfig.DeadTime = 0;
  sBreakDeadTimeConfig.BreakState = TIM_BREAK_DISABLE; sBreakDeadTimeConfig.BreakPolarity = TIM_BREAKPOLARITY_HIGH;
  sBreakDeadTimeConfig.AutomaticOutput = TIM_AUTOMATICOUTPUT_ENABLE;
  if (HAL_TIMEx_ConfigBreakDeadTime(&htim1, &sBreakDeadTimeConfig) != HAL_OK) Error_Handler();
  HAL_TIM_MspPostInit(&htim1);
}

static void MX_TIM2_Init(void) {
  TIM_ClockConfigTypeDef sClockSourceConfig = {0}; TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};
  htim2.Instance = TIM2; htim2.Init.Prescaler = 71; htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 19999; htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim2) != HAL_OK) Error_Handler();
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim2, &sClockSourceConfig) != HAL_OK) Error_Handler();
  if (HAL_TIM_PWM_Init(&htim2) != HAL_OK) Error_Handler();
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET; sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK) Error_Handler();
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = GARRA_STOP;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_1) != HAL_OK) Error_Handler();
  HAL_TIM_MspPostInit(&htim2);
}

static void MX_TIM3_Init(void) {
  TIM_ClockConfigTypeDef sClockSourceConfig = {0}; TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};
  htim3.Instance = TIM3; htim3.Init.Prescaler = 71; htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 19999; htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim3) != HAL_OK) Error_Handler();
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim3, &sClockSourceConfig) != HAL_OK) Error_Handler();
  if (HAL_TIM_PWM_Init(&htim3) != HAL_OK) Error_Handler();
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET; sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK) Error_Handler();
  sConfigOC.OCMode = TIM_OCMODE_PWM1; sConfigOC.Pulse = 0; sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_1) != HAL_OK) Error_Handler();
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_2) != HAL_OK) Error_Handler();
  HAL_TIM_MspPostInit(&htim3);
}

static void MX_USART2_UART_Init(void) {
  huart2.Instance = USART2; huart2.Init.BaudRate = 115200; huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1; huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX; huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart2) != HAL_OK) Error_Handler();
}

static void MX_DMA_Init(void) {
  __HAL_RCC_DMA1_CLK_ENABLE();
}

static void MX_GPIO_Init(void) {
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  __HAL_RCC_GPIOD_CLK_ENABLE(); __HAL_RCC_GPIOA_CLK_ENABLE(); __HAL_RCC_GPIOB_CLK_ENABLE();
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4|GPIO_PIN_5|GPIO_PIN_10, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_1|GPIO_PIN_14|GPIO_PIN_15|GPIO_PIN_8|GPIO_PIN_9, GPIO_PIN_RESET);

  GPIO_InitStruct.Pin = GPIO_PIN_4|GPIO_PIN_5|GPIO_PIN_10;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP; GPIO_InitStruct.Pull = GPIO_NOPULL; GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  GPIO_InitStruct.Pin = GPIO_PIN_1|GPIO_PIN_14|GPIO_PIN_15|GPIO_PIN_8|GPIO_PIN_9;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP; GPIO_InitStruct.Pull = GPIO_NOPULL; GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  GPIO_InitStruct.Pin = GPIO_PIN_12|GPIO_PIN_13;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING; GPIO_InitStruct.Pull = GPIO_PULLDOWN;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  GPIO_InitStruct.Pin = GPIO_PIN_5;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT; GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  HAL_NVIC_SetPriority(EXTI15_10_IRQn, 0, 0); HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);
}

/* USER CODE BEGIN 4 */

// Trama: T:cv,ct,cd,det,obj,modo,rec,dep,yaw,ox,oy,paso,bat,tr,fl,cmd,tc,pr,pg,pb*XX
void Telemetria_Enviar(void) {
    int cv = (int)lroundf(voltaje_bateria * 100.0f);
    int ct = (int)lroundf(temperatura_c * 10.0f);
    int cd = (int)lroundf(distancia_sharp_cm);
    int cy = (int)Normalizar_Angulo(Rumbo());
    int ox = (int)roundf(pos_x);
    int oy = (int)roundf(pos_y);
    uint8_t fl = (search_saved ? 1 : 0) | (drop_saved ? 2 : 0) | ((rec_fase & 3) << 2) |
                 (mpu_ok ? 16 : 0) | (rgb_ok ? 32 : 0) | (oled_ok ? 64 : 0) | (calibrando ? 128 : 0);

    int pr = (int)tcs_r; if (pr > 100) pr = 100;
    int pg = (int)tcs_g; if (pg > 100) pg = 100;
    int pb = (int)tcs_b; if (pb > 100) pb = 100;

    char tx[144];
    int n = snprintf(tx, sizeof(tx), "T:%d,%d,%d,%c,%c,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%u,%d,%d,%d",
                     cv, ct, cd, color_detectado, color_objetivo, modo_autonomo,
                     pelotas_recolectadas, pelotas_depositadas, cy, ox, oy, (int)paso_auto,
                     (int)bat_baja, (int)ronda_s, (int)fl, (int)ultimo_byte,
                     (unsigned)tcs_c, pr, pg, pb);
    if (n > 0 && n < (int)sizeof(tx) - 6) {
        uint8_t cs = 0;
        for (int i = 0; i < n; i++) cs ^= (uint8_t)tx[i];
        n += snprintf(&tx[n], sizeof(tx) - n, "*%02X\n", cs);
        HAL_UART_Transmit(&huart2, (uint8_t*)tx, (uint16_t)n, 30);
    }
}

void Control_Comandos(char cmd) {
    if (cmd == '\n' || cmd == '\r' || cmd == ' ') return;
    if (HAL_GetTick() < BOOT_GUARD_MS && cmd != 'X' && cmd != 'x') return;
    ultimo_byte = (uint8_t)cmd;
    tiempo_ultimo_comando = HAL_GetTick();

    switch (cmd) {
        case 'X': case 'x':
            if (modo_autonomo) {
                modo_autonomo = 0;
                color_confirmado = 0;
                color_objetivo = 'N';
                Motores_Frenar();
                Garra_Detener();
            } else {
                Motores_Manual_Set(0, 0);
            }
            break;

        case 'T': case 't':
            modo_autonomo = 0;
            color_confirmado = 0;
            color_objetivo = 'N';
            Motores_Frenar();
            Garra_Detener();
            break;

        case 'Z': case 'z':
            if (!modo_autonomo) {
                Motores_Frenar();
                search_saved = 0; drop_saved = 0;
                num_wp1 = 0; num_wp2 = 0;
                rec_fase = 1;
                Cero_Encoders(); Rumbo_Cero(); Pose_Cero();
                HAL_Delay(300); HAL_IWDG_Refresh(&hiwdg);
                if (!mpu_ok) mpu_ok = MPU6050_Init();
                if (mpu_ok) { MPU6050_Calibrar(); ultimo_tiempo_imu = HAL_GetTick(); }
                Cero_Encoders(); Rumbo_Cero(); Pose_Cero();
                Registrar_Waypoint(0.0f, 0.0f);
                rumbo_seg = 0.0f;
                t_led_blanco_hasta = HAL_GetTick() + 200U;
            }
            break;

        // G: guarda zona de busqueda sin mover el brazo (elevacion manual con U/J)
        case 'G': case 'g':
            if (modo_autonomo) break;
            if (rec_fase != 1) { t_led_error_hasta = HAL_GetTick() + 800U; break; }
            search_x = pos_x; search_y = pos_y; search_yaw = Rumbo(); search_saved = 1;
            if (num_wp1 == 0 || hypotf(search_x - ruta_x[num_wp1 - 1], search_y - ruta_y[num_wp1 - 1]) > 3.0f) {
                Registrar_Waypoint(search_x, search_y);
            }
            rec_fase = 2; num_wp2 = 0;
            Registrar_Waypoint(search_x, search_y);
            rumbo_seg = search_yaw;
            t_led_blanco_hasta = HAL_GetTick() + 300U;
            break;

        // M: guarda canasta sin subir el brazo automaticamente (elevacion manual con U/J)
        case 'M': case 'm':
            if (modo_autonomo) break;
            if (rec_fase != 2) { t_led_error_hasta = HAL_GetTick() + 800U; break; }
            drop_x = pos_x; drop_y = pos_y; drop_yaw = Rumbo(); drop_saved = 1;
            if (num_wp2 == 0 || hypotf(drop_x - ruta2_x[num_wp2 - 1], drop_y - ruta2_y[num_wp2 - 1]) > 3.0f) {
                Registrar_Waypoint(drop_x, drop_y);
            }
            rec_fase = 3;
            t_led_blanco_hasta = HAL_GetTick() + 300U;
            break;

        case 'R': case 'r':
            if (!modo_autonomo && rec_fase == 3) {
                Motores_Frenar();
                Rumbo_Cero();
                Pose_Cero();
                t_led_blanco_hasta = HAL_GetTick() + 300U;
            } else if (!modo_autonomo) {
                t_led_error_hasta = HAL_GetTick() + 800U;
            }
            break;

        case 'P': case 'p':
            if (!modo_autonomo) {
                if (rec_fase != 3 || !search_saved || !drop_saved || bat_baja) {
                    t_led_error_hasta = HAL_GetTick() + 800U;
                    break;
                }
                Motores_Frenar();
                if (color_objetivo != 'R' && color_objetivo != 'B' &&
                    color_objetivo != 'G' && color_objetivo != 'Y') {
                    color_objetivo = 'N';
                    color_confirmado = 0;
                } else {
                    color_confirmado = 1;
                }
                num_rechazados = 0;
                pelotas_recolectadas = 0;
                pelotas_depositadas  = 0;
                timeouts_ronda = 0;
                ronda_s = 0;
                modo_autonomo = 1;
                Reset_Paso_Auto(AUTO_ESPERAR_COLOR);
            }
            break;

        case '1': color_objetivo = 'R'; color_confirmado = 1; num_rechazados = 0; break;
        case '2': color_objetivo = 'B'; color_confirmado = 1; num_rechazados = 0; break;
        case '3': color_objetivo = 'G'; color_confirmado = 1; num_rechazados = 0; break;
        case '4': color_objetivo = 'Y'; color_confirmado = 1; num_rechazados = 0; break;

        case 'W': case 'w': if (!modo_autonomo) Motores_Manual_Set(VEL_MANUAL_LINEAL, VEL_MANUAL_LINEAL); break;
        case 'S': case 's': if (!modo_autonomo) Motores_Manual_Set(-VEL_MANUAL_LINEAL, -VEL_MANUAL_LINEAL); break;
        case 'A': case 'a': if (!modo_autonomo) Motores_Manual_Set(-VEL_MANUAL_GIRO, VEL_MANUAL_GIRO); break;
        case 'D': case 'd': if (!modo_autonomo) Motores_Manual_Set(VEL_MANUAL_GIRO, -VEL_MANUAL_GIRO); break;

        // Control manual independiente de brazo (U/J) y garra en 2 toques (O/C)
        case 'U': case 'u': if (!modo_autonomo) Brazo_SetPosicion(1); break;
        case 'J': case 'j': if (!modo_autonomo) Brazo_SetPosicion(0); break;
        case 'O': case 'o':
            if (!modo_autonomo) {
                if (garra_pct >= (GARRA_PCT_ABIERTA - 2.0f)) {
                    garra_pct = GARRA_PCT_ABIERTA - 10.0f;
                }
                Garra_Abrir();
            }
            break;
        case 'C': case 'c':
            if (!modo_autonomo) {
                if (garra_pct <= (GARRA_PCT_CERRADA + 2.0f)) {
                    garra_pct = GARRA_PCT_CERRADA + 10.0f;
                }
                Garra_Cerrar();
            }
            break;
        case 'H': case 'h': Garra_Detener(); break;

        case 'V': case 'v': tcs_calibrar_pend = 1; break;
        case 'K': case 'k': if (!modo_autonomo) Color_Aprender(); break;
    }
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart) {
    if (huart->Instance == USART2) {
        uint8_t next = (rx_head + 1) % RX_BUF_SIZE;
        if (next != rx_tail) {
            rx_ring[rx_head] = rx_byte;
            rx_head = next;
        }
        if (HAL_UART_Receive_IT(&huart2, &rx_byte, 1) != HAL_OK) {
            uart_rearm_pend = 1;
        }
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart) {
    if (huart->Instance == USART2) {
        __HAL_UART_CLEAR_OREFLAG(huart);
        if (HAL_UART_Receive_IT(&huart2, &rx_byte, 1) != HAL_OK) {
            uart_rearm_pend = 1;
        }
    }
}

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin) {
    static uint32_t t_izq = 0, t_der = 0;
    uint32_t ahora = HAL_GetTick();
    if (GPIO_Pin == GPIO_PIN_12) { if ((ahora - t_izq) >= 3U) { enc_izq += dir_izq; odo_izq += dir_izq; t_izq = ahora; } }
    if (GPIO_Pin == GPIO_PIN_13) { if ((ahora - t_der) >= 3U) { enc_der += dir_der; odo_der += dir_der; t_der = ahora; } }
}
/* USER CODE END 4 */

void Error_Handler(void) { __disable_irq(); while (1) { } }
#ifdef USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line) { }
#endif
