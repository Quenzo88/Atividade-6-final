#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/adc.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/sensor.h>

// ==== Configurações das Threads ====
#define STACK_SIZE 1024 // Tamanho da memória (pilha) para cada thread
#define PRIORITY 5      // Prioridade das threads no sistema operacional
// ==== Configurações do ADC ====
#define ADC_RESOLUTION       12                   // Resolução de 12 bits (0 a 4095)
#define ADC_GAIN             ADC_GAIN_1           // Ganho 1x (sem amplificação)
#define ADC_REFERENCE        ADC_REF_INTERNAL     // Usa a tensão de referência interna
#define ADC_ACQUISITION_TIME ADC_ACQ_TIME_DEFAULT // Tempo padrão de amostragem
#define ADC_CHANNEL_ID       0                    // Canal físico 0 do ADC
#define ADC_VREF_MV          3300                 // Tensão máxima de referência: 3.3V (3300mV)

// ==== Mapeamento de Hardware (Device Tree) ====

// 1. Acelerômetro (I2C)
static const struct device *const accel = DEVICE_DT_GET(DT_NODELABEL(mma8451q));

// Buffer global para guardar o valor cru lido pelo ADC
static int16_t sample_buffer;

// 2. LED de indicação
#define LED_C_NODE DT_ALIAS(led1)
static const struct gpio_dt_spec ledc = GPIO_DT_SPEC_GET(LED_C_NODE, gpios);

// 3. Botão (Pino PTA4)
// Configurado manualmente, apontando para a porta GPIOA, pino 4.
static const struct gpio_dt_spec button = {
    .port = DEVICE_DT_GET(DT_NODELABEL(gpioa)),
    .pin  = 4,
    .dt_flags = 0,
};

// Estrutura que o Zephyr usa para gerenciar o "callback" (a função da interrupção)
static struct gpio_callback button_cb_data;

// ==== Máquina de Estados ====
enum modo_exibicao {
    MODO_ADC,
    MODO_COMPLETO
};

// A palavra 'volatile' impede que o compilador ignore essa variável, 
// já que ela será alterada subitamente pela interrupção do botão.
volatile enum modo_exibicao modo_atual = MODO_COMPLETO;


// ==== Rotina de Interrupção (ISR) do Botão ====
// Essa função roda instantaneamente assim que o botão (PTA4) for pressionado
void buttonIsr(const struct device *dev, struct gpio_callback *cb, uint32_t pins)
{
    // Alterna o modo de exibição
    if (modo_atual == MODO_ADC) {
        modo_atual = MODO_COMPLETO;
    } else {
        modo_atual = MODO_ADC;
    }
    
    // Inverte o estado do LED (se estava aceso, apaga; se apagado, acende)
    gpio_pin_toggle_dt(&ledc);
    
    // Imprime no terminal qual é o novo modo
    printk("Modo alternado para: %s\n", modo_atual == MODO_ADC ? "ADC" : "COMPLETO");
}


// ==== Thread 1: Leitura do ADC ====
void ADC(void *arg1, void *arg2, void *arg3)
{
    // Obtém o hardware do conversor analógico-digital
    const struct device *adc_dev = DEVICE_DT_GET(DT_NODELABEL(adc0));

    if (!device_is_ready(adc_dev)) {
        printk("Erro: ADC não está pronto\n");
        return;
    }

    // Configura o canal físico com as regras definidas lá no topo
    struct adc_channel_cfg channel_cfg = {
        .gain             = ADC_GAIN,
        .reference        = ADC_REFERENCE,
        .acquisition_time = ADC_ACQUISITION_TIME,
        .channel_id       = ADC_CHANNEL_ID,
        .differential     = 0, // Modo simples (não diferencial)
    };

    if (adc_channel_setup(adc_dev, &channel_cfg) != 0) {
        printk("Erro ao configurar canal ADC\n");
        return;
    }

    // Prepara a "missão" de leitura: qual canal ler e onde salvar o resultado
    struct adc_sequence sequence = {
        .channels    = BIT(ADC_CHANNEL_ID),
        .buffer      = &sample_buffer,
        .buffer_size = sizeof(sample_buffer),
        .resolution  = ADC_RESOLUTION,
    };

    // Loop infinito da Thread do ADC
    while (1) {
        // Manda o hardware fazer a leitura e preencher o 'sample_buffer'
        int err = adc_read(adc_dev, &sequence);
        
        if (err != 0) {
            printk("Falha na leitura do ADC: %d\n", err);
        } else {
            // Converte o valor cru (0-4095) para uma tensão real (0-3300 milivolts)
            int32_t mv = sample_buffer;
            adc_raw_to_millivolts(ADC_VREF_MV, ADC_GAIN, ADC_RESOLUTION, &mv);
            
            printk("ADC: %d (raw), %d mV\n", sample_buffer, mv);
        }
        
        // A thread vai dormir por 500ms, liberando o processador para outras tarefas
        k_sleep(K_MSEC(500));
    }
}


// ==== Thread 2: Leitura do Acelerômetro ====
void Acelerometro(void *arg1, void *arg2, void *arg3)
{
    // O tipo 'sensor_value' guarda números com casas decimais (val1.val2)
    struct sensor_value accel_x, accel_y, accel_z;
    int ret;
    uint32_t tempo_ms = 0;

    // Cabeçalho bonito no terminal ao iniciar
    printk("\n========================================\n");
    printk("  FRDM-KL25Z - Acelerometro MMA8451Q\n");
    printk("========================================\n");
    printk("I2C0: PTE24 (SCL), PTE25 (SDA)\n");
    printk("========================================\n\n");

    if (!device_is_ready(accel)) {
        printk("ERRO: Acelerometro nao esta pronto!\n");
        return;
    }

    printk("Acelerometro inicializado com sucesso!\n");
    printk("Iniciando leituras a cada 1000ms...\n\n");

    // Loop infinito da Thread do Acelerômetro
    while (1) {
        // Pede ao sensor via I2C para atualizar os dados internos
        ret = sensor_sample_fetch(accel);

        // Só processa e imprime os dados se o botão estiver no MODO_COMPLETO
        if (modo_atual == MODO_COMPLETO) {
            if (ret) {
                printk("Erro ao ler sensor: %d\n", ret);
            } else {
                // Puxa os dados individuais de cada eixo
                sensor_channel_get(accel, SENSOR_CHAN_ACCEL_X, &accel_x);
                sensor_channel_get(accel, SENSOR_CHAN_ACCEL_Y, &accel_y);
                sensor_channel_get(accel, SENSOR_CHAN_ACCEL_Z, &accel_z);

                // Imprime os valores montando a parte inteira (val1) e a decimal (val2)
                printk("T: %u, X: %d.%06d, Y: %d.%06d, Z: %d.%06d\r\n",
                       tempo_ms,
                       accel_x.val1, abs(accel_x.val2),
                       accel_y.val1, abs(accel_y.val2),
                       accel_z.val1, abs(accel_z.val2));
            }
            tempo_ms += 1000; // Incrementa o cronômetro visual da tela
        }

        // A thread vai dormir por 1 segundo, independentemente do modo atual
        k_sleep(K_MSEC(1000));
    }
}


// ==== Criação Automática das Threads ====
// O Zephyr constrói e dá o "Play" nessas duas threads sozinho durante o boot da placa.
K_THREAD_DEFINE(adc_tid,  STACK_SIZE, ADC,          NULL, NULL, NULL, PRIORITY, 0, 0);
K_THREAD_DEFINE(acel_tid, STACK_SIZE, Acelerometro, NULL, NULL, NULL, PRIORITY, 0, 0);


// ==== Função Principal (Configurações base) ====
void main(void)
{
    printk("Main iniciou - Configurando periféricos...\n");

    // 1. Configura o pino do LED como saída e já desliga ele de imediato
    if (!device_is_ready(ledc.port)) {
        printk("Erro: LED GPIO não pronto.\n");
        return;
    }
    gpio_pin_configure_dt(&ledc, GPIO_OUTPUT_INACTIVE);

    // 2. Configura o pino do Botão
    if (!device_is_ready(button.port)) {
        printk("Erro: Button GPIO não pronto.\n");
        return;
    }
    
    // Diz que é uma entrada com resistor Pull-Up (Sinal=1 quando solto)
    gpio_pin_configure(button.port, button.pin, GPIO_INPUT | GPIO_PULL_UP);
    
    // Configura a interrupção para disparar na borda de descida (Sinal cai de 1 para 0 ao apertar)
    gpio_pin_interrupt_configure(button.port, button.pin, GPIO_INT_EDGE_FALLING);
    
    // Conecta a função 'buttonIsr' ao evento do pino
    gpio_init_callback(&button_cb_data, buttonIsr, BIT(button.pin));
    gpio_add_callback(button.port, &button_cb_data);

    printk("Sistema pronto. Modo inicial: COMPLETO\n");
    printk("Pressione o botao (PTA4) para alternar modos.\n");

    // O Main terminou o trabalho de setup. Agora ele entra em um loop infinito 

    while (1) {
        k_sleep(K_MSEC(2000));
    }
}