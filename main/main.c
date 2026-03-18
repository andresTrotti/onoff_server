/* main.c - Application main entry point */

#include <stdio.h>
#include <string.h>
#include <inttypes.h>

#include "esp_log.h"
#include "nvs_flash.h"

#include "esp_ble_mesh_defs.h"
#include "esp_ble_mesh_common_api.h"
#include "esp_ble_mesh_networking_api.h"
#include "esp_ble_mesh_provisioning_api.h"
#include "esp_ble_mesh_config_model_api.h"
#include "esp_ble_mesh_local_data_operation_api.h"



#include "board.h"
#include "ble_mesh_example_init.h"

#include "esp_bt_main.h"
#include "esp_gatt_common_api.h"

#include "esp_ble_mesh_proxy_api.h"

#define TAG "KRK_SPEAKER_MESH"

// ============================================================================
// [!] IMPORTANTE 1: IDENTIFICADORES DE HARDWARE (El Filtro de iOS)
// Estos deben ser EXACTAMENTE iguales a Speaker.speakerCid y Speaker.speakerPid en tu Swift
// ============================================================================
#define CID_ESP 0x0ED0 // Company ID (Reemplaza si tu app usa otro)
#define PID_ESP 0x0001 // Product ID (Reemplaza con el valor de Speaker.speakerPid)
#define VID_ESP 0x7001 // Version ID 


#define ESP_BLE_MESH_VND_MODEL_ID_SERVER 0x1111 // [!] EL ID CORRECTO QUE BUSCA iOS

// Macro para crear Vendor Opcodes de 3 bytes fácilmente
#define OP_KRK(opcode) ESP_BLE_MESH_MODEL_OP_3(opcode, CID_ESP)

// 2. OPCODES ESPECÍFICOS DE LA BOCINA (Mapeados desde Swift)
// ============================================================================
#define OP_LOGO_GET    OP_KRK(0xC6)
#define OP_LOGO_SET    OP_KRK(0xC7)
#define OP_DELAY_GET   OP_KRK(0xD3)
#define OP_DELAY_SET   OP_KRK(0xD4)
#define OP_STANDBY_GET OP_KRK(0xC8)
#define OP_STANDBY_SET OP_KRK(0xC9)

// ============================================================================
// 2. OPCODES UNIVERSALES (Combinan tu instrucción con el Company ID)
// ============================================================================
#define ESP_BLE_MESH_VND_MODEL_OP_GET    ESP_BLE_MESH_MODEL_OP_3(0x01, CID_ESP)
#define ESP_BLE_MESH_VND_MODEL_OP_SET    ESP_BLE_MESH_MODEL_OP_3(0x02, CID_ESP)
#define ESP_BLE_MESH_VND_MODEL_OP_STATUS ESP_BLE_MESH_MODEL_OP_3(0x03, CID_ESP)

// ============================================================================
// 3. SUB-COMANDOS (El Byte 0 del Payload enviado desde Swift)
// ============================================================================
#define SUB_CMD_PROVISION_STATUS 0x01
#define SUB_CMD_LOGO             0x06
#define SUB_CMD_STANDBY          0x08
#define SUB_CMD_DELAY            0x13

// Variables simuladas (Hardware real irá aquí)
static uint8_t current_logo_status = 0;
static uint16_t current_delay_val = 0;


static uint8_t dev_uuid[16] = {
    0xaa, 0x55, 0x11, 0x12, 0x24, 0x44, 0x55, 0x66,
    0x77, 0x88, 0x99, 0xaa, 0xbb, 0xcc, 0xdd, 0xee
};

// --- CONFIGURACIÓN DE LOS MODELOS ---
static esp_ble_mesh_cfg_srv_t config_server = {
    .net_transmit = ESP_BLE_MESH_TRANSMIT(2, 20),
    .relay = ESP_BLE_MESH_RELAY_DISABLED,
    .relay_retransmit = ESP_BLE_MESH_TRANSMIT(2, 20),
    .beacon = ESP_BLE_MESH_BEACON_ENABLED,
#if defined(CONFIG_BLE_MESH_GATT_PROXY_SERVER)
    .gatt_proxy = ESP_BLE_MESH_GATT_PROXY_ENABLED,
#else
    .gatt_proxy = ESP_BLE_MESH_GATT_PROXY_NOT_SUPPORTED,
#endif
#if defined(CONFIG_BLE_MESH_FRIEND)
    .friend_state = ESP_BLE_MESH_FRIEND_ENABLED,
#else
    .friend_state = ESP_BLE_MESH_FRIEND_NOT_SUPPORTED,
#endif
    .default_ttl = 7,
};


// ============================================================================
// 3. TABLA DE OPERACIONES DEL VENDOR MODEL
// ============================================================================
static esp_ble_mesh_model_op_t vnd_opcodes[] = {
    // { Opcode, Longitud Mínima del Payload en Bytes }
    { OP_LOGO_GET,    0 }, // GET no necesita payload
    { OP_LOGO_SET,    1 }, // SET necesita 1 byte (ON/OFF)
    { OP_DELAY_GET,   0 }, // GET no necesita payload
    { OP_DELAY_SET,   2 }, // SET necesita 2 bytes (Little Endian)
    { OP_STANDBY_GET, 0 },
    { OP_STANDBY_SET, 1 },
     { ESP_BLE_MESH_VND_MODEL_OP_GET, 1 }, // Exige mínimo 1 byte (el sub-comando)
    { ESP_BLE_MESH_VND_MODEL_OP_SET, 1 }, // Exige mínimo 1 byte (el sub-comando)
    ESP_BLE_MESH_MODEL_OP_END
};

ESP_BLE_MESH_MODEL_PUB_DEFINE(vnd_pub, 20, ROLE_NODE);

static esp_ble_mesh_model_t root_models[] = {
    ESP_BLE_MESH_MODEL_CFG_SRV(&config_server),
};

static esp_ble_mesh_model_t vendor_models[] = {
    ESP_BLE_MESH_VENDOR_MODEL(CID_ESP, ESP_BLE_MESH_VND_MODEL_ID_SERVER,
                              vnd_opcodes, &vnd_pub, NULL),
};

static esp_ble_mesh_elem_t elements[] = {
    ESP_BLE_MESH_ELEMENT(0, root_models, vendor_models),
};

// [!] IMPORTANTE 2: COMPOSICIÓN DEL NODO (Pasar el filtro de iOS)
static esp_ble_mesh_comp_t composition = {
    .cid = CID_ESP,
    .pid = PID_ESP, // Esto evita el error "NotAKrkSpeaker" en Swift
    .vid = VID_ESP,
    .element_count = ARRAY_SIZE(elements),
    .elements = elements,
};

// --- PROVISIONING ---
static esp_ble_mesh_prov_t provision = {
    .uuid = dev_uuid,
    .output_size = 0,
    .output_actions = 0,
    .input_size = 0,
    .input_actions = 0,
};

/*static void enable_proxy_task(void *arg) {
    // Le damos 5 segundos a iOS para que cierre la conexión física y destrabe el SDK
    vTaskDelay(pdMS_TO_TICKS(5000)); 
    
    esp_err_t err = esp_ble_mesh_proxy_identity_enable();
    if (err == ESP_OK) {
        ESP_LOGI(TAG, "🚀 Node Identity activado. ¡El ESP32 está anunciando el puerto 1828 para iOS!");
    } else {
        ESP_LOGE(TAG, "❌ Error activando Node Identity: %d", err);
    }
    
    // La tarea se auto-destruye al terminar
    vTaskDelete(NULL);
}*/


static void enable_proxy_task(void *arg) {
    // 1. Esperamos a que iOS detecte la desconexión física
    vTaskDelay(pdMS_TO_TICKS(2000)); 

    // 2. Intentamos habilitar el Proxy
    esp_err_t err = esp_ble_mesh_proxy_identity_enable();
    
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Error inicial habilitando Proxy: %d", err);
        // Si falla, intentamos deshabilitar y habilitar de nuevo el nodo para refrescar
        esp_ble_mesh_node_prov_disable(ESP_BLE_MESH_PROV_GATT);
        vTaskDelay(pdMS_TO_TICKS(500));
        err = esp_ble_mesh_proxy_identity_enable();
    }

    if (err == ESP_OK) {
        ESP_LOGI(TAG, "🚀 Node Identity activado. Ahora el servicio 1828 debería ser visible.");
    }
    
    vTaskDelete(NULL);
}




// 2. Tu callback de aprovisionamiento actualizado
static void prov_complete(uint16_t net_idx, uint16_t addr, uint8_t flags, uint32_t iv_index)
{
    ESP_LOGI(TAG, "Provisioning OK! net_idx: 0x%04x, addr: 0x%04x", net_idx, addr);
    board_led_operation(LED_G, LED_OFF);

    // Lanzamos la tarea y dejamos que el Bluetooth se desconecte naturalmente
    xTaskCreate(enable_proxy_task, "proxy_task", 2048, NULL, 5, NULL);
}
static void example_ble_mesh_provisioning_cb(esp_ble_mesh_prov_cb_event_t event,
                                             esp_ble_mesh_prov_cb_param_t *param)
{
    if (event == ESP_BLE_MESH_NODE_PROV_COMPLETE_EVT) {
    


            ESP_LOGI(TAG, "Provisioning completo.");

        // --- PASO CLAVE ---
        // Deshabilitamos el servicio 1827 (GATT) y los anuncios de prov (ADV)
        esp_ble_mesh_node_prov_disable(ESP_BLE_MESH_PROV_ADV | ESP_BLE_MESH_PROV_GATT);
        
        // Llamamos a tu lógica de retraso para el proxy
        prov_complete(param->node_prov_complete.net_idx, 
                      param->node_prov_complete.addr,
                      param->node_prov_complete.flags, 
                      param->node_prov_complete.iv_index);
    }
}

static void example_ble_mesh_config_server_cb(esp_ble_mesh_cfg_server_cb_event_t event,
                                              esp_ble_mesh_cfg_server_cb_param_t *param)
{
    ESP_LOGI(TAG,"LLAMANO DE LA FUNCION EXAMPLE MESH");
    if (event == ESP_BLE_MESH_CFG_SERVER_STATE_CHANGE_EVT) {
        switch (param->ctx.recv_op) {
            case ESP_BLE_MESH_MODEL_OP_APP_KEY_ADD:
            
                ESP_LOGI(TAG, "✅ ÉXITO: La app iOS inyectó la AppKey en el ESP32.");
                break;
                
            case ESP_BLE_MESH_MODEL_OP_MODEL_APP_BIND:
                ESP_LOGI(TAG, "✅ ÉXITO: La app iOS enlazó la AppKey a nuestro modelo Vendor.");
                ESP_LOGI(TAG, "     ¡El ESP32 ya está listo para recibir comandos de Logo y Delay!");
                break;
                
            case ESP_BLE_MESH_MODEL_OP_MODEL_SUB_ADD:
                ESP_LOGI(TAG, "ℹ️ INFO: La app iOS suscribió el ESP32 a un grupo (Group Address).");
                break;
                
            default:
                ESP_LOGI(TAG, "ℹ️ Comando de configuración recibido del iPhone: opcode 0x%04x", param->ctx.recv_op);
                break;
        }
    }
}

// ============================================================================
// 4. EL CEREBRO DEL VENDOR MODEL (Procesador de Opcodes Directos)
// ============================================================================
static void example_ble_mesh_custom_model_cb(esp_ble_mesh_model_cb_event_t event,
                                             esp_ble_mesh_model_cb_param_t *param)
{
    if (event == ESP_BLE_MESH_MODEL_OPERATION_EVT) {
        uint32_t opcode = param->model_operation.opcode;
        uint8_t *data = param->model_operation.msg;
        uint16_t length = param->model_operation.length;

        uint8_t response_buffer[10]; 
        uint16_t response_len = 0;
        uint32_t response_opcode = opcode; // Por defecto respondemos con el mismo opcode

        ESP_LOGI(TAG, "=> Mensaje Recibido! Opcode: 0x%06x, Longitud: %d", opcode, length);

        switch (opcode) {
            // --- LOGO ---
            case OP_LOGO_SET:
                if (length >= 1) {
                    current_logo_status = data[0]; // Ahora el dato está directo en el índice 0
                    ESP_LOGI(TAG, "Configurando Logo: %s", current_logo_status ? "ON" : "OFF");
                }
                // Caemos intencionalmente al GET para enviar el status de vuelta
            case OP_LOGO_GET:
                response_buffer[0] = current_logo_status;
                response_len = 1;
                response_opcode = OP_LOGO_GET; // En Swift tu handler escucha el 0xC6
                break;

            // --- DELAY ---
            case OP_DELAY_SET:
                if (length >= 2) {
                    current_delay_val = data[0] | (data[1] << 8); // Swift envía en Little Endian
                    ESP_LOGI(TAG, "Configurando Delay: %d ms", current_delay_val);
                }
                // Caemos al GET para responder
            case OP_DELAY_GET:
                response_buffer[0] = (uint8_t)(current_delay_val & 0xFF);
                response_buffer[1] = (uint8_t)((current_delay_val >> 8) & 0xFF);
                response_len = 2;
                response_opcode = OP_DELAY_GET; // Asumimos que Swift escucha el 0xD3
                break;
                
            default:
                ESP_LOGW(TAG, "Opcode no procesado por el Switch: 0x%06x", opcode);
                break;
        }

        // --- ENVIAR RESPUESTA AL iPHONE ---
        if (response_len > 0) {
            ESP_LOGI(TAG, "<= Enviando Respuesta... Opcode: 0x%06x", response_opcode);
            esp_ble_mesh_server_model_send_msg(
                param->model_operation.model, 
                param->model_operation.ctx,
                response_opcode, 
                response_len, 
                response_buffer
            );
        }
    }
}

static esp_err_t ble_mesh_init(void)
{
    esp_ble_mesh_register_prov_callback(example_ble_mesh_provisioning_cb);
    esp_ble_mesh_register_config_server_callback(example_ble_mesh_config_server_cb);
    esp_ble_mesh_register_custom_model_callback(example_ble_mesh_custom_model_cb);
    

    esp_err_t err = esp_ble_mesh_init(&provision, &composition);
    if (err != ESP_OK) return err;

    err = esp_ble_mesh_node_prov_enable((esp_ble_mesh_prov_bearer_t)(ESP_BLE_MESH_PROV_ADV | ESP_BLE_MESH_PROV_GATT));
    if (err != ESP_OK) return err;

    ESP_LOGI(TAG, "Nodo BLE Mesh inicializado. Esperando provisionamiento...");
    board_led_operation(LED_G, LED_ON);

    return ESP_OK;
}

void app_main(void)
{
    esp_err_t err;
    ESP_LOGI(TAG, "Arrancando sistema logs funcionando...");
    printf("Arrancando sistema printf...");

    board_init();

    err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(err);

    err = bluetooth_init();
    if (err) return;
    ESP_LOGI(TAG, "bluetooth init successfully");

    ble_mesh_get_dev_uuid(dev_uuid);
    
    err = ble_mesh_init();
    if (err) ESP_LOGE(TAG, "Error iniciando malla (err %d)", err);
}
