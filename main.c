#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <sys/time.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "esp_err.h"
#include "esp_log.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_wifi.h"
#include "esp_http_server.h"
#include "esp_timer.h"

#include "driver/ledc.h"
#include "esp_adc/adc_oneshot.h"

#include "nvs.h"
#include "nvs_flash.h"
#include "cJSON.h"

#define TAG "SMART_LAMP"
#define AP_SSID "SmartLamp"
#define AP_PASS_DEFAULT "Lamp-Setup-8261"
#define AP_PASS_MAX_LEN 64
#define PWM_FREQ_HZ 5000
#define PWM_RESOLUTION LEDC_TIMER_13_BIT
#define PWM_MAX ((1U << 13) - 1U)
#define CONTROL_PERIOD_US 100000LL
#define MAX_HTTP_BODY 2048
#define MAX_SLOTS 8
#define SETTINGS_MAGIC 0x4C4D5032u  // "LMP2"

/*
 * Anti-oscillation параметры для auto-режима:
 *   AUTO_TARGET_PERIOD_TICKS — как часто обновлять цель (100 мс × N)
 *   AUTO_TARGET_DEADBAND     — мёртвая зона (%), игнорировать меньшие изменения
 *   AUTO_SLEW_STEP           — шаг плавного изменения яркости (% за 100 мс)
 *   ADC_FILTER_OLD           — вес старого значения при сглаживании ADC (из 8)
 *
 * Увеличь deadband / уменьши slew → стабильнее, но медленнее реагирует на изменения света.
 */
#define AUTO_TARGET_PERIOD_TICKS 30   // 3 сек
#define AUTO_TARGET_DEADBAND 10       // ±10% игнорируем
#define AUTO_SLEW_STEP 2              // 2% за 100 мс = 20% в секунду
#define ADC_FILTER_OLD 7              // 7/8 старая + 1/8 новая

#define TRY3(call) do {                                      \
    esp_err_t _err = ESP_FAIL;                               \
    for (int _attempt = 0; _attempt < 3; ++_attempt) {        \
        _err = (call);                                       \
        if (_err == ESP_OK) break;                           \
        ESP_LOGW(TAG, #call " failed (%s), attempt %d/3",    \
                 esp_err_to_name(_err), _attempt + 1);       \
        vTaskDelay(pdMS_TO_TICKS(250));                      \
    }                                                        \
    if (_err != ESP_OK) return _err;                         \
} while (0)

typedef struct {
    uint16_t start_minute;
    uint16_t end_minute;
    uint8_t brightness;
    uint8_t warmth;
    uint8_t work;
    uint8_t enabled;
} schedule_slot_t;

typedef struct {
    uint32_t magic;
    uint8_t auto_mode;
    uint8_t brightness;
    uint8_t warmth;
    uint8_t slot_count;
    uint16_t sensor_dark;
    uint16_t sensor_bright;
    schedule_slot_t slots[MAX_SLOTS];
} lamp_settings_t;

static lamp_settings_t settings = {
    .magic = SETTINGS_MAGIC,
    .auto_mode = 1,
    .brightness = 70,
    .warmth = 70,
    .slot_count = 1,
    .sensor_dark = 300,
    .sensor_bright = 3300,
    .slots = {
        {14 * 60, 15 * 60, 80, 0, 1, 0},
    }
};

static char ap_password[AP_PASS_MAX_LEN] = AP_PASS_DEFAULT;

static adc_oneshot_unit_handle_t adc_handle;
static esp_timer_handle_t control_timer;
static volatile bool clock_valid;
static volatile int timezone_offset_min;
static volatile int applied_brightness = -1;

/* Anti-oscillation state */
static int adc_filtered = -1;
static int auto_target = -1;
static int auto_brightness = -1;
static int auto_ticks = 0;

static float work_seconds;
static int nonwork_ticks;
static int reminder_phase = -1;
static int reminder_phase_ticks;

static const char HTML_PAGE[] =
"<!doctype html><html lang='ru'><head><meta charset='utf-8'>"
"<meta name='viewport' content='width=device-width,initial-scale=1'>"
"<title>Arch Light</title><style>"
"*{box-sizing:border-box}"
"body{font:16px Arial,sans-serif;max-width:640px;margin:0 auto;padding:16px;background:#f0f2f5;color:#222;min-height:100vh}"
"h1{margin:8px 0 16px;font-size:22px;text-align:center}"
".tabs{display:flex;gap:4px;margin-bottom:16px;background:#dde1e6;padding:4px;border-radius:10px}"
".tab{flex:1;padding:10px;border:0;border-radius:8px;background:transparent;cursor:pointer;font-weight:bold;color:#555;font-size:14px}"
".tab.active{background:#fff;color:#000;box-shadow:0 1px 3px rgba(0,0,0,0.1)}"
".tab-content{display:none}.tab-content.active{display:block}"
".card{background:#fff;padding:20px;border-radius:14px;margin:14px 0;box-shadow:0 1px 3px rgba(0,0,0,0.05)}"
"input[type=range]{width:100%;height:24px;border-radius:12px;-webkit-appearance:none;appearance:none;outline:none;cursor:pointer}"
"input[type=range]::-webkit-slider-thumb{-webkit-appearance:none;width:26px;height:26px;border-radius:50%;background:#fff;cursor:pointer;box-shadow:0 2px 6px rgba(0,0,0,0.3);border:2px solid #eee}"
"input[type=range]::-moz-range-thumb{width:26px;height:26px;border-radius:50%;background:#fff;cursor:pointer;box-shadow:0 2px 6px rgba(0,0,0,0.3);border:2px solid #eee}"
"#brightness{background:linear-gradient(to right,#333,#fff)}"
"#warmth{background:linear-gradient(to right,#a8d8ff,#ffb84d)}"
"#sensor-dark{background:linear-gradient(to right,#222,#888)}"
"#sensor-bright{background:linear-gradient(to right,#888,#eee)}"
"button.primary{padding:12px 20px;border:0;border-radius:10px;background:#222;color:#fff;cursor:pointer;font-weight:bold;width:100%;margin-top:12px;font-size:15px}"
"button.primary:active{background:#000}"
"button.add{background:#2a8;padding:12px;border:0;border-radius:10px;color:#fff;cursor:pointer;font-weight:bold;width:100%;font-size:15px;margin-top:10px}"
".slot{background:#f8f8f8;padding:14px;border-radius:10px;margin:10px 0;border:1px solid #e0e0e0}"
".slot.disabled{opacity:0.6}"
".slot-row{display:grid;grid-template-columns:1fr 1fr;gap:8px;margin-bottom:8px}"
".slot label{display:block;font-size:12px;color:#666;margin-bottom:3px}"
".slot input[type=time],.slot input[type=number]{width:100%;padding:8px;border:1px solid #ccc;border-radius:6px;font:inherit}"
".slot .checks{display:flex;gap:14px;margin:8px 0;flex-wrap:wrap}"
".slot .checks label{display:flex;align-items:center;gap:5px;font-size:14px;color:#333;margin:0}"
".slot .actions{display:flex;gap:8px;margin-top:8px}"
".slot .actions button{flex:1;padding:8px;border:0;border-radius:6px;cursor:pointer;font:inherit;font-size:13px;font-weight:bold}"
".slot .actions .save-btn{background:#2a8;color:#fff}"
".slot .actions .del-btn{background:#c33;color:#fff}"
".status{text-align:center;color:#2a8;font-size:14px;margin-top:12px;min-height:20px}"
".hint{font-size:13px;color:#666;margin:4px 0 12px;line-height:1.4}"
".hint b{color:#222}"
".slider-label{display:flex;justify-content:space-between;margin-bottom:6px;font-size:14px}"
".slider-label b{color:#000}"
".autoswitch{display:flex;align-items:center;gap:10px;margin-bottom:18px;font-size:15px;cursor:pointer}"
".autoswitch input{width:20px;height:20px;cursor:pointer}"
".pwd-input{width:100%;padding:12px;border:1px solid #ccc;border-radius:8px;font:inherit;margin-top:10px;font-size:15px}"
"</style></head><body>"
"<h1>Arch Light</h1>"
"<div class='tabs'>"
"<button class='tab active' data-tab='main' onclick='showTab(\"main\")'>Лампа</button>"
"<button class='tab' data-tab='schedule' onclick='showTab(\"schedule\")'>Расписание</button>"
"<button class='tab' data-tab='settings' onclick='showTab(\"settings\")'>Настройки</button>"
"</div>"
"<div id='main' class='tab-content active'><div class='card'>"
"<label class='autoswitch'><input type='checkbox' id='auto' checked> Автоматическая яркость по датчику</label>"
"<div class='slider-label'><span>Яркость</span><b id='brightness-val'>70%</b></div>"
"<input type='range' id='brightness' min='0' max='100' value='70'>"
"<div class='slider-label' style='margin-top:18px'><span>Холодный ↔ Тёплый</span><b id='warmth-val'>70% тёплого</b></div>"
"<input type='range' id='warmth' min='0' max='100' value='70'>"
"<button class='primary' onclick='sendSettings()'>Применить</button>"
"<div class='status' id='status'></div></div></div>"
"<div id='schedule' class='tab-content'><div class='card'>"
"<div class='hint'><b>Активен</b> — слот применяется. <b>Рабочий</b> — учитывается в таймере разминки (2 ч работы → напоминание миганием).</div>"
"<div id='slots'></div>"
"<button class='add' onclick='addSlot()'>+ Добавить промежуток</button>"
"<button class='primary' onclick='saveAllSlots()'>Сохранить расписание</button>"
"<div class='status' id='sched-status'></div></div></div>"
"<div id='settings' class='tab-content'>"
"<div class='card'>"
"<div class='hint'>Смена пароля Wi-Fi (8–63 символа). После изменения переподключитесь к сети с новым паролем — Wi-Fi перезапустится через 1 секунду.</div>"
"<input type='password' class='pwd-input' id='new-pwd' placeholder='Новый пароль' minlength='8' maxlength='63'>"
"<input type='password' class='pwd-input' id='new-pwd2' placeholder='Повторите пароль' minlength='8' maxlength='63'>"
"<button class='primary' onclick='changePassword()'>Сменить пароль</button>"
"<div class='status' id='pwd-status'></div></div>"
"<div class='card'>"
"<div class='hint'>Калибровка датчика освещённости. <b>Темно</b> — ADC в темноте (яркость 100%). <b>Светло</b> — ADC при ярком свете (яркость 0%).</div>"
"<div class='slider-label'><span>Порог «темно» (ADC)</span><b id='sd-v'>300</b></div>"
"<input type='range' id='sensor-dark' min='0' max='4095' value='300'>"
"<div class='slider-label' style='margin-top:18px'><span>Порог «светло» (ADC)</span><b id='sb-v'>3300</b></div>"
"<input type='range' id='sensor-bright' min='0' max='4095' value='3300'>"
"<button class='primary' onclick='sendCalibration()'>Сохранить калибровку</button>"
"<div class='status' id='cal-status'></div></div></div>"
"<script>"
"const $=id=>document.getElementById(id);"
"let slotsData=[];"
"function showTab(name){"
"document.querySelectorAll('.tab').forEach(t=>t.classList.toggle('active',t.dataset.tab===name));"
"document.querySelectorAll('.tab-content').forEach(c=>c.classList.toggle('active',c.id===name));}"
"$('brightness').oninput=()=>$('brightness-val').textContent=$('brightness').value+'%';"
"$('warmth').oninput=()=>$('warmth-val').textContent=$('warmth').value+'% тёплого';"
"$('sensor-dark').oninput=()=>$('sd-v').textContent=$('sensor-dark').value;"
"$('sensor-bright').oninput=()=>$('sb-v').textContent=$('sensor-bright').value;"
"function loadSettings(){fetch('/get').then(r=>r.json()).then(d=>{"
"$('auto').checked=!!d.auto;"
"$('brightness').value=d.brightness;$('brightness-val').textContent=d.brightness+'%';"
"$('warmth').value=d.warmth;$('warmth-val').textContent=d.warmth+'% тёплого';"
"if(d.sensor_dark){$('sensor-dark').value=d.sensor_dark;$('sd-v').textContent=d.sensor_dark;}"
"if(d.sensor_bright){$('sensor-bright').value=d.sensor_bright;$('sb-v').textContent=d.sensor_bright;}"
"slotsData=(d.slots||[]).map(s=>({...s}));renderSlots();"
"}).catch(e=>console.log(e));}"
"function sendSettings(){fetch('/set',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({auto:$('auto').checked,brightness:+$('brightness').value,warmth:+$('warmth').value})}).then(r=>r.text()).then(t=>{$('status').textContent=t;setTimeout(()=>$('status').textContent='',2500);});}"
"function sendCalibration(){fetch('/set',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({sensor_dark:+$('sensor-dark').value,sensor_bright:+$('sensor-bright').value})}).then(r=>r.text()).then(t=>{$('cal-status').textContent=t;setTimeout(()=>$('cal-status').textContent='',2500);});}"
"function minsToStr(m){const h=Math.floor(m/60),mm=m%60;return String(h).padStart(2,'0')+':'+String(mm).padStart(2,'0');}"
"function strToMins(s){const a=s.split(':');return (+a[0])*60+(+a[1]);}"
"function renderSlots(){"
"const c=$('slots');c.innerHTML='';"
"slotsData.forEach((s,idx)=>{"
"const el=document.createElement('div');"
"el.className='slot'+(s.enabled?'':' disabled');"
"el.innerHTML=`<div class='slot-row'>"
"<div><label>Начало</label><input type='time' class='s-start' value='${minsToStr(s.start)}'></div>"
"<div><label>Конец</label><input type='time' class='s-end' value='${minsToStr(s.end)}'></div></div>"
"<div class='slot-row'>"
"<div><label>Яркость %</label><input type='number' min='0' max='100' class='s-bright' value='${s.brightness}'></div>"
"<div><label>Тёплый %</label><input type='number' min='0' max='100' class='s-warm' value='${s.warmth}'></div></div>"
"<div class='checks'>"
"<label title='Слот активен. Если выключен — промежуток не применяется'><input type='checkbox' class='s-en' ${s.enabled?'checked':''}> Активен</label>"
"<label title='Учитывать в таймере разминки: 2 ч работы → мигание'><input type='checkbox' class='s-work' ${s.work?'checked':''}> Рабочий</label></div>"
"<div class='actions'>"
"<button class='save-btn' onclick='saveSlot(${idx})'>Сохранить</button>"
"<button class='del-btn' onclick='deleteSlot(${idx})'>Удалить</button></div>`;"
"c.appendChild(el);});}"
"function getSlotFromDOM(idx){"
"const el=$('slots').children[idx];"
"return{start:strToMins(el.querySelector('.s-start').value),"
"end:strToMins(el.querySelector('.s-end').value),"
"brightness:Math.max(0,Math.min(100,+el.querySelector('.s-bright').value)),"
"warmth:Math.max(0,Math.min(100,+el.querySelector('.s-warm').value)),"
"enabled:el.querySelector('.s-en').checked,"
"work:el.querySelector('.s-work').checked};}"
"function sendSlots(){"
"fetch('/schedule',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({slots:slotsData})})"
".then(r=>r.text()).then(t=>{$('sched-status').textContent=t;setTimeout(()=>$('sched-status').textContent='',2500);});}"
"function saveSlot(idx){slotsData[idx]=getSlotFromDOM(idx);sendSlots();}"
"function deleteSlot(idx){if(!confirm('Удалить этот промежуток?'))return;"
"slotsData=slotsData.map((_,i)=>getSlotFromDOM(i));"
"slotsData.splice(idx,1);renderSlots();sendSlots();}"
"function addSlot(){if(slotsData.length>=8){$('sched-status').textContent='Максимум 8 промежутков';return;}"
"slotsData=slotsData.map((_,i)=>getSlotFromDOM(i));"
"slotsData.push({start:0,end:0,brightness:60,warmth:50,enabled:true,work:false});"
"renderSlots();}"
"function saveAllSlots(){slotsData=slotsData.map((_,i)=>getSlotFromDOM(i));sendSlots();}"
"function changePassword(){"
"const p1=$('new-pwd').value,p2=$('new-pwd2').value;"
"if(p1.length<8){$('pwd-status').textContent='Минимум 8 символов';return;}"
"if(p1!==p2){$('pwd-status').textContent='Пароли не совпадают';return;}"
"$('pwd-status').textContent='Применение...';"
"fetch('/password',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({password:p1})})"
".then(r=>r.text()).then(t=>{$('pwd-status').textContent=t;})"
".catch(()=>{$('pwd-status').textContent='Wi-Fi перезапускается. Переподключитесь.';});}"
"function syncTime(){fetch('/time',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({epoch:Math.floor(Date.now()/1000),tz:-new Date().getTimezoneOffset()})}).catch(()=>{});}"
"loadSettings();syncTime();setInterval(syncTime,60000);"
"</script></body></html>";

static esp_err_t save_settings(void)
{
    nvs_handle_t handle;
    esp_err_t err = nvs_open("lamp", NVS_READWRITE, &handle);
    if (err != ESP_OK) return err;
    err = nvs_set_blob(handle, "settings", &settings, sizeof(settings));
    if (err == ESP_OK) err = nvs_commit(handle);
    nvs_close(handle);
    return err;
}

static void load_settings(void)
{
    nvs_handle_t handle;
    if (nvs_open("lamp", NVS_READONLY, &handle) != ESP_OK) return;
    lamp_settings_t tmp;
    size_t size = sizeof(tmp);
    esp_err_t err = nvs_get_blob(handle, "settings", &tmp, &size);
    nvs_close(handle);
    if (err != ESP_OK || size != sizeof(settings) || tmp.magic != SETTINGS_MAGIC) {
        ESP_LOGW(TAG, "No valid saved settings; using defaults");
        return;
    }
    if (tmp.slot_count > MAX_SLOTS) tmp.slot_count = MAX_SLOTS;
    if (tmp.sensor_dark > 4000) tmp.sensor_dark = 300;
    if (tmp.sensor_bright > 4095) tmp.sensor_bright = 3300;
    if (tmp.sensor_bright <= tmp.sensor_dark) tmp.sensor_bright = tmp.sensor_dark + 1000;
    settings = tmp;
}

static esp_err_t save_password(const char *pwd)
{
    nvs_handle_t handle;
    esp_err_t err = nvs_open("lamp", NVS_READWRITE, &handle);
    if (err != ESP_OK) return err;
    err = nvs_set_str(handle, "password", pwd);
    if (err == ESP_OK) err = nvs_commit(handle);
    nvs_close(handle);
    return err;
}

static void load_password(void)
{
    nvs_handle_t handle;
    if (nvs_open("lamp", NVS_READONLY, &handle) != ESP_OK) return;
    size_t len = sizeof(ap_password);
    if (nvs_get_str(handle, "password", ap_password, &len) != ESP_OK) {
        ESP_LOGW(TAG, "No saved password; using default");
        strncpy(ap_password, AP_PASS_DEFAULT, AP_PASS_MAX_LEN - 1);
        ap_password[AP_PASS_MAX_LEN - 1] = '\0';
    }
    nvs_close(handle);
}

static esp_err_t init_nvs(void)
{
    esp_err_t err = ESP_FAIL;
    for (int attempt = 0; attempt < 3; ++attempt) {
        err = nvs_flash_init();
        if (err == ESP_OK) return ESP_OK;
        if (err == ESP_ERR_NVS_NO_FREE_PAGES ||
            err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
            esp_err_t erase_err = nvs_flash_erase();
            if (erase_err != ESP_OK) return erase_err;
        } else {
            ESP_LOGW(TAG, "NVS init attempt %d/3: %s",
                     attempt + 1, esp_err_to_name(err));
            vTaskDelay(pdMS_TO_TICKS(250));
        }
    }
    return err;
}

static esp_err_t init_leds(void)
{
    ledc_timer_config_t timer = {
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .duty_resolution = PWM_RESOLUTION,
        .timer_num = LEDC_TIMER_0,
        .freq_hz = PWM_FREQ_HZ,
        .clk_cfg = LEDC_AUTO_CLK
    };
    TRY3(ledc_timer_config(&timer));

    /* Тёплая лента → GPIO26 (CHANNEL_0), холодная → GPIO25 (CHANNEL_1) */
    ledc_channel_config_t warm = {
        .gpio_num = 26,
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .channel = LEDC_CHANNEL_0,
        .intr_type = LEDC_INTR_DISABLE,
        .timer_sel = LEDC_TIMER_0,
        .duty = 0,
        .hpoint = 0
    };
    TRY3(ledc_channel_config(&warm));

    ledc_channel_config_t cold = warm;
    cold.gpio_num = 25;
    cold.channel = LEDC_CHANNEL_1;
    TRY3(ledc_channel_config(&cold));
    return ESP_OK;
}

static esp_err_t init_sensor(void)
{
    adc_oneshot_unit_init_cfg_t unit_cfg = {
        .unit_id = ADC_UNIT_1,
        .ulp_mode = ADC_ULP_MODE_DISABLE
    };
    TRY3(adc_oneshot_new_unit(&unit_cfg, &adc_handle));

    adc_oneshot_chan_cfg_t channel_cfg = {
        .atten = ADC_ATTEN_DB_12,
        .bitwidth = ADC_BITWIDTH_DEFAULT
    };
    TRY3(adc_oneshot_config_channel(adc_handle, ADC_CHANNEL_6, &channel_cfg));
    return ESP_OK;
}

static int clamp_percent(int value)
{
    if (value < 0) return 0;
    if (value > 100) return 100;
    return value;
}

static bool get_local_minute(int *minute_of_day)
{
    if (!clock_valid) return false;
    time_t now = time(NULL);
    now += (time_t)timezone_offset_min * 60;
    struct tm tm_now;
    if (gmtime_r(&now, &tm_now) == NULL) return false;
    *minute_of_day = tm_now.tm_hour * 60 + tm_now.tm_min;
    return true;
}

static bool minute_in_slot(int now, const schedule_slot_t *slot)
{
    if (!slot->enabled || slot->start_minute == slot->end_minute) return false;
    if (slot->start_minute < slot->end_minute)
        return now >= slot->start_minute && now < slot->end_minute;
    return now >= slot->start_minute || now < slot->end_minute;
}

static int map_adc_to_brightness(int adc)
{
    int dark = settings.sensor_dark;
    int bright = settings.sensor_bright;
    if (bright <= dark) return 50;
    if (adc <= dark) return 100;
    if (adc >= bright) return 0;
    return 100 - (adc - dark) * 100 / (bright - dark);
}

static void set_channel_duty(ledc_channel_t ch, int percent)
{
    if (percent < 0) percent = 0;
    if (percent > 100) percent = 100;
    uint32_t duty = (uint32_t)percent * PWM_MAX / 100;
    ledc_set_duty(LEDC_LOW_SPEED_MODE, ch, duty);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, ch);
}

static void apply_pwm(int brightness, int warmth, bool force_off)
{
    int warm_percent = 0;
    int cold_percent = 0;

    if (!force_off && brightness > 0) {
        if (warmth <= 2) {
            cold_percent = brightness;
        } else if (warmth >= 98) {
            warm_percent = brightness;
        } else {
            warm_percent = brightness * warmth / 100;
            cold_percent = brightness * (100 - warmth) / 100;
        }
    }

    set_channel_duty(LEDC_CHANNEL_0, warm_percent);
    set_channel_duty(LEDC_CHANNEL_1, cold_percent);
}

static void control_tick(void *arg)
{
    (void)arg;

    /* 1. Читаем ADC и сглаживаем */
    int raw = 0;
    if (adc_oneshot_read(adc_handle, ADC_CHANNEL_6, &raw) == ESP_OK) {
        if (adc_filtered < 0) {
            adc_filtered = raw;
        } else {
            adc_filtered = (adc_filtered * ADC_FILTER_OLD + raw) / (ADC_FILTER_OLD + 1);
        }
    }

    int brightness = settings.brightness;
    int warmth = settings.warmth;
    bool is_work = false;
    bool schedule_active = false;

    int minute_now;
    if (get_local_minute(&minute_now)) {
        for (int i = 0; i < settings.slot_count && i < MAX_SLOTS; ++i) {
            if (minute_in_slot(minute_now, &settings.slots[i])) {
                brightness = settings.slots[i].brightness;
                warmth = settings.slots[i].warmth;
                is_work = settings.slots[i].work;
                schedule_active = true;
                break;
            }
        }
    }

    if (schedule_active) {
        /* Расписание перекрывает auto, сбрасываем auto-состояние */
        auto_brightness = -1;
        auto_target = -1;
        auto_ticks = 0;
    } else if (settings.auto_mode) {
        /* Первый вход в auto — стартуем с текущей применённой яркости */
        if (auto_brightness < 0) {
            auto_brightness = (applied_brightness >= 0) ? applied_brightness : settings.brightness;
            auto_target = auto_brightness;
            auto_ticks = 0;
        }

        /* Обновляем цель раз в AUTO_TARGET_PERIOD_TICKS, с мёртвой зоной */
        if (++auto_ticks >= AUTO_TARGET_PERIOD_TICKS && adc_filtered >= 0) {
            auto_ticks = 0;
            int new_target = map_adc_to_brightness(adc_filtered);
            int diff = new_target - auto_target;
            if (diff < 0) diff = -diff;
            if (diff >= AUTO_TARGET_DEADBAND) {
                auto_target = new_target;
            }
        }

        /* Плавно ползём к цели */
        if (auto_brightness < auto_target) {
            auto_brightness += AUTO_SLEW_STEP;
            if (auto_brightness > auto_target) auto_brightness = auto_target;
        } else if (auto_brightness > auto_target) {
            auto_brightness -= AUTO_SLEW_STEP;
            if (auto_brightness < auto_target) auto_brightness = auto_target;
        }
        brightness = auto_brightness;
    } else {
        /* Ручной режим */
        auto_brightness = -1;
        auto_target = -1;
        auto_ticks = 0;
    }

    brightness = clamp_percent(brightness);
    warmth = clamp_percent(warmth);

    if (!schedule_active && warmth <= 35) is_work = true;

    if (is_work && brightness > 5) {
        work_seconds += 0.1f;
        nonwork_ticks = 0;
        if (work_seconds >= 7200.0f && reminder_phase < 0) {
            reminder_phase = 0;
            reminder_phase_ticks = 0;
        }
    } else {
        nonwork_ticks++;
        if (nonwork_ticks >= 3000) {
            work_seconds = 0;
            reminder_phase = -1;
            reminder_phase_ticks = 0;
        }
    }

    bool reminder_off = false;
    if (reminder_phase >= 0) {
        reminder_phase_ticks++;
        reminder_off = ((reminder_phase % 2) == 0);
        if (reminder_phase_ticks >= 5) {
            reminder_phase_ticks = 0;
            reminder_phase++;
            if (reminder_phase >= 6) {
                reminder_phase = -1;
                work_seconds = 0;
            }
        }
    }

    applied_brightness = brightness;
    apply_pwm(brightness, warmth, reminder_off);
}

static esp_err_t read_body(httpd_req_t *req, char *buffer, size_t capacity)
{
    if (req->content_len <= 0 || req->content_len >= capacity)
        return ESP_ERR_INVALID_SIZE;
    int received = httpd_req_recv(req, buffer, req->content_len);
    if (received != req->content_len) return ESP_FAIL;
    buffer[received] = '\0';
    return ESP_OK;
}

static esp_err_t root_handler(httpd_req_t *req)
{
    httpd_resp_set_type(req, "text/html; charset=utf-8");
    return httpd_resp_send(req, HTML_PAGE, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t get_handler(httpd_req_t *req)
{
    cJSON *json = cJSON_CreateObject();
    cJSON_AddBoolToObject(json, "auto", settings.auto_mode);
    cJSON_AddNumberToObject(json, "brightness", settings.brightness);
    cJSON_AddNumberToObject(json, "warmth", settings.warmth);
    cJSON_AddNumberToObject(json, "sensor_dark", settings.sensor_dark);
    cJSON_AddNumberToObject(json, "sensor_bright", settings.sensor_bright);

    cJSON *slots = cJSON_AddArrayToObject(json, "slots");
    for (int i = 0; i < settings.slot_count && i < MAX_SLOTS; ++i) {
        cJSON *s = cJSON_CreateObject();
        cJSON_AddNumberToObject(s, "start", settings.slots[i].start_minute);
        cJSON_AddNumberToObject(s, "end", settings.slots[i].end_minute);
        cJSON_AddNumberToObject(s, "brightness", settings.slots[i].brightness);
        cJSON_AddNumberToObject(s, "warmth", settings.slots[i].warmth);
        cJSON_AddBoolToObject(s, "enabled", settings.slots[i].enabled);
        cJSON_AddBoolToObject(s, "work", settings.slots[i].work);
        cJSON_AddItemToArray(slots, s);
    }

    char *str = cJSON_PrintUnformatted(json);
    cJSON_Delete(json);
    if (!str) return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "OOM");

    httpd_resp_set_type(req, "application/json");
    httpd_resp_sendstr(req, str);
    cJSON_free(str);
    return ESP_OK;
}

static esp_err_t set_handler(httpd_req_t *req)
{
    char body[MAX_HTTP_BODY];
    if (read_body(req, body, sizeof(body)) != ESP_OK)
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid body");

    cJSON *json = cJSON_Parse(body);
    if (!json) return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid JSON");

    bool need_reset = false;

    cJSON *auto_item = cJSON_GetObjectItemCaseSensitive(json, "auto");
    if (cJSON_IsBool(auto_item)) {
        bool new_val = cJSON_IsTrue(auto_item);
        if (new_val != settings.auto_mode) need_reset = true;
        settings.auto_mode = new_val;
    }

    cJSON *brightness = cJSON_GetObjectItemCaseSensitive(json, "brightness");
    if (cJSON_IsNumber(brightness)) {
        settings.brightness = clamp_percent(brightness->valueint);
    }

    cJSON *warmth = cJSON_GetObjectItemCaseSensitive(json, "warmth");
    if (cJSON_IsNumber(warmth)) {
        settings.warmth = clamp_percent(warmth->valueint);
    }

    cJSON *sd = cJSON_GetObjectItemCaseSensitive(json, "sensor_dark");
    if (cJSON_IsNumber(sd)) {
        int v = sd->valueint;
        if (v < 0) v = 0;
        if (v > 4095) v = 4095;
        if (v != settings.sensor_dark) need_reset = true;
        settings.sensor_dark = (uint16_t)v;
    }

    cJSON *sb = cJSON_GetObjectItemCaseSensitive(json, "sensor_bright");
    if (cJSON_IsNumber(sb)) {
        int v = sb->valueint;
        if (v < 0) v = 0;
        if (v > 4095) v = 4095;
        if (v != settings.sensor_bright) need_reset = true;
        settings.sensor_bright = (uint16_t)v;
    }

    if (settings.sensor_bright <= settings.sensor_dark) {
        settings.sensor_bright = settings.sensor_dark + 100;
        if (settings.sensor_bright > 4095) settings.sensor_bright = 4095;
    }

    if (need_reset) {
        auto_brightness = -1;
        auto_target = -1;
        auto_ticks = 0;
    }

    cJSON_Delete(json);
    esp_err_t err = save_settings();
    if (err != ESP_OK) return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Save failed");
    return httpd_resp_sendstr(req, "Сохранено");
}

static esp_err_t schedule_handler(httpd_req_t *req)
{
    char body[MAX_HTTP_BODY];
    if (read_body(req, body, sizeof(body)) != ESP_OK)
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid body");

    cJSON *json = cJSON_Parse(body);
    cJSON *slots = json ? cJSON_GetObjectItemCaseSensitive(json, "slots") : NULL;
    if (!cJSON_IsArray(slots)) {
        if (json) cJSON_Delete(json);
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Expected array of slots");
    }

    int n = cJSON_GetArraySize(slots);
    if (n < 0 || n > MAX_SLOTS) {
        cJSON_Delete(json);
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Too many slots");
    }

    for (int i = 0; i < n; i++) {
        cJSON *slot = cJSON_GetArrayItem(slots, i);
        cJSON *start = cJSON_GetObjectItemCaseSensitive(slot, "start");
        cJSON *end = cJSON_GetObjectItemCaseSensitive(slot, "end");
        cJSON *b = cJSON_GetObjectItemCaseSensitive(slot, "brightness");
        cJSON *w = cJSON_GetObjectItemCaseSensitive(slot, "warmth");
        cJSON *en = cJSON_GetObjectItemCaseSensitive(slot, "enabled");
        cJSON *work = cJSON_GetObjectItemCaseSensitive(slot, "work");

        if (!cJSON_IsNumber(start) || !cJSON_IsNumber(end) ||
            !cJSON_IsNumber(b) || !cJSON_IsNumber(w)) {
            cJSON_Delete(json);
            return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Bad slot values");
        }

        settings.slots[i].start_minute = start->valueint < 0 ? 0 :
            (start->valueint > 1439 ? 1439 : start->valueint);
        settings.slots[i].end_minute = end->valueint < 0 ? 0 :
            (end->valueint > 1439 ? 1439 : end->valueint);
        settings.slots[i].brightness = clamp_percent(b->valueint);
        settings.slots[i].warmth = clamp_percent(w->valueint);
        settings.slots[i].enabled = cJSON_IsTrue(en);
        settings.slots[i].work = cJSON_IsTrue(work);
    }
    settings.slot_count = (uint8_t)n;

    cJSON_Delete(json);
    esp_err_t err = save_settings();
    if (err != ESP_OK) return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Save failed");
    return httpd_resp_sendstr(req, "Расписание сохранено");
}

static esp_err_t time_handler(httpd_req_t *req)
{
    char body[128];
    if (read_body(req, body, sizeof(body)) != ESP_OK)
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid body");

    cJSON *json = cJSON_Parse(body);
    cJSON *epoch = json ? cJSON_GetObjectItemCaseSensitive(json, "epoch") : NULL;
    cJSON *tz = json ? cJSON_GetObjectItemCaseSensitive(json, "tz") : NULL;
    if (!cJSON_IsNumber(epoch) || !cJSON_IsNumber(tz)) {
        if (json) cJSON_Delete(json);
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Bad time");
    }

    int offset = tz->valueint;
    if (offset < -840 || offset > 840 || epoch->valuedouble < 1700000000.0) {
        cJSON_Delete(json);
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Time out of range");
    }

    struct timeval tv = {
        .tv_sec = (time_t)epoch->valuedouble,
        .tv_usec = 0
    };
    timezone_offset_min = offset;
    settimeofday(&tv, NULL);
    clock_valid = true;
    cJSON_Delete(json);
    return httpd_resp_sendstr(req, "Часы синхронизированы");
}

static void apply_wifi_password_task(void *arg)
{
    (void)arg;
    vTaskDelay(pdMS_TO_TICKS(1000));
    ESP_LOGI(TAG, "Restarting AP with new password");
    esp_wifi_stop();
    wifi_config_t cfg = {0};
    strncpy((char *)cfg.ap.ssid, AP_SSID, sizeof(cfg.ap.ssid) - 1);
    strncpy((char *)cfg.ap.password, ap_password, sizeof(cfg.ap.password) - 1);
    cfg.ap.ssid_len = strlen(AP_SSID);
    cfg.ap.channel = 1;
    cfg.ap.max_connection = 4;
    cfg.ap.authmode = WIFI_AUTH_WPA2_PSK;
    cfg.ap.pmf_cfg.required = false;
    esp_wifi_set_config(WIFI_IF_AP, &cfg);
    esp_wifi_start();
    ESP_LOGI(TAG, "AP restarted");
    vTaskDelete(NULL);
}

static esp_err_t password_handler(httpd_req_t *req)
{
    char body[256];
    if (read_body(req, body, sizeof(body)) != ESP_OK)
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid body");

    cJSON *json = cJSON_Parse(body);
    cJSON *pwd = json ? cJSON_GetObjectItemCaseSensitive(json, "password") : NULL;
    if (!cJSON_IsString(pwd) || !pwd->valuestring) {
        if (json) cJSON_Delete(json);
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Bad password");
    }

    size_t len = strlen(pwd->valuestring);
    if (len < 8 || len >= AP_PASS_MAX_LEN) {
        cJSON_Delete(json);
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Password 8-63 chars");
    }

    strncpy(ap_password, pwd->valuestring, AP_PASS_MAX_LEN - 1);
    ap_password[AP_PASS_MAX_LEN - 1] = '\0';
    cJSON_Delete(json);

    esp_err_t err = save_password(ap_password);
    if (err != ESP_OK)
        return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Save failed");

    httpd_resp_sendstr(req, "Пароль сохранён. AP перезапустится через 1 сек.");
    xTaskCreate(apply_wifi_password_task, "wifi_pwd", 3072, NULL, 5, NULL);
    return ESP_OK;
}

static esp_err_t start_webserver(void)
{
    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    config.max_uri_handlers = 8;
    config.stack_size = 8192;
    httpd_handle_t server = NULL;
    TRY3(httpd_start(&server, &config));

    httpd_uri_t root = {.uri = "/", .method = HTTP_GET, .handler = root_handler};
    httpd_uri_t get = {.uri = "/get", .method = HTTP_GET, .handler = get_handler};
    httpd_uri_t set = {.uri = "/set", .method = HTTP_POST, .handler = set_handler};
    httpd_uri_t schedule = {.uri = "/schedule", .method = HTTP_POST, .handler = schedule_handler};
    httpd_uri_t sync_time = {.uri = "/time", .method = HTTP_POST, .handler = time_handler};
    httpd_uri_t pwd = {.uri = "/password", .method = HTTP_POST, .handler = password_handler};

    TRY3(httpd_register_uri_handler(server, &root));
    TRY3(httpd_register_uri_handler(server, &get));
    TRY3(httpd_register_uri_handler(server, &set));
    TRY3(httpd_register_uri_handler(server, &schedule));
    TRY3(httpd_register_uri_handler(server, &sync_time));
    TRY3(httpd_register_uri_handler(server, &pwd));
    ESP_LOGI(TAG, "Web server: http://192.168.4.1/");
    return ESP_OK;
}

static esp_err_t start_wifi_ap(void)
{
    TRY3(esp_netif_init());
    esp_err_t ev_err = esp_event_loop_create_default();
    if (ev_err != ESP_OK && ev_err != ESP_ERR_INVALID_STATE) return ev_err;
    if (esp_netif_create_default_wifi_ap() == NULL) return ESP_FAIL;

    wifi_init_config_t init_cfg = WIFI_INIT_CONFIG_DEFAULT();
    TRY3(esp_wifi_init(&init_cfg));

    wifi_config_t wifi_cfg = {0};
    strncpy((char *)wifi_cfg.ap.ssid, AP_SSID, sizeof(wifi_cfg.ap.ssid) - 1);
    strncpy((char *)wifi_cfg.ap.password, ap_password, sizeof(wifi_cfg.ap.password) - 1);
    wifi_cfg.ap.ssid_len = strlen(AP_SSID);
    wifi_cfg.ap.channel = 1;
    wifi_cfg.ap.max_connection = 4;
    wifi_cfg.ap.authmode = WIFI_AUTH_WPA2_PSK;
    wifi_cfg.ap.pmf_cfg.required = false;

    TRY3(esp_wifi_set_mode(WIFI_MODE_AP));
    TRY3(esp_wifi_set_config(WIFI_IF_AP, &wifi_cfg));
    TRY3(esp_wifi_start());

    ESP_LOGI(TAG, "AP SSID: %s", AP_SSID);
    ESP_LOGI(TAG, "AP password: %s", ap_password);
    return ESP_OK;
}

void app_main(void)
{
    esp_err_t err = init_nvs();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "NVS init failed: %s", esp_err_to_name(err));
        return;
    }

    load_settings();
    load_password();

    err = init_leds();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "LED init failed: %s", esp_err_to_name(err));
        return;
    }

    err = init_sensor();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "ADC init failed: %s", esp_err_to_name(err));
        return;
    }

    err = start_wifi_ap();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Wi-Fi AP start failed: %s", esp_err_to_name(err));
        return;
    }

    err = start_webserver();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Web server start failed: %s", esp_err_to_name(err));
        return;
    }

    const esp_timer_create_args_t timer_args = {
        .callback = control_tick,
        .arg = NULL,
        .dispatch_method = ESP_TIMER_TASK,
        .name = "lamp_control"
    };

    err = esp_timer_create(&timer_args, &control_timer);
    if (err == ESP_OK) err = esp_timer_start_periodic(control_timer, CONTROL_PERIOD_US);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Control timer start failed: %s", esp_err_to_name(err));
        return;
    }

    ESP_LOGI(TAG, "Arch Light ready. Connect to Wi-Fi and open http://192.168.4.1");
}
