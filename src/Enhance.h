// 安全 / 稳定性 / 功能增强模块（看门狗、传感器故障、风扇联锁、NTP、湿度闭环、断电恢复、MQTT 自动发现）
// 由 main.cpp 在前向声明之后 include，可直接使用 main.cpp 中的全局变量。
#pragma once
#include <esp_task_wdt.h>
#include <time.h>

// ---------- 参数 ----------
#define WDT_TIMEOUT_S 30              // 任务看门狗超时(s)，主循环卡死则复位（复位后引脚默认关闭加热）
#define ABS_MAX_TEMP 115.0f           // 绝对过温阈值(℃)，与设定温度无关
#define ABS_MAX_RECOVER_TEMP 50.0f    // 过温故障降到该温度以下才允许手动清除
#define SENSOR_FAIL_LIMIT 5           // 连续异常读数次数(约1.5s)后判定传感器故障
#define SENSOR_RECOVER_COUNT 10       // 传感器连续正常次数后自动恢复
#define SENSOR_MAX_JUMP 10.0f         // 单次读数允许的最大跳变(℃)
#define HEAT_FAIL_PWM 200             // 加热失效检测：输出不低于该值
#define HEAT_FAIL_TIME_MS 300000UL    // 加热失效检测：持续时间
#define HEAT_FAIL_MIN_RISE 1.0f       // 加热失效检测：该时间内至少升温(℃)
#define HEAT_FAIL_ERR 3.0f            // 加热失效检测：距目标至少差(℃)
#define PWM_RISE_PER_SEC 60           // 加热PWM上升斜率限制(每秒)，下降不限
#define RUN_SAVE_INTERVAL_MS 60000UL  // 运行状态写入NVS间隔
#define HUM_MIN_RUN_MS 900000UL       // 湿度闭环：开机后至少运行15分钟才判定
#define NTP_TZ "CST-8"

static const char* SENSOR_FAULT_CODE = "Temp Sensor Error!";

// ---------- MQTT 主题 ----------
const char* TOPIC_AVAILABILITY = "dryer/status";
const char* TOPIC_SET_HUM_CTL = "dryer/control/hum_ctl";
const char* TOPIC_SET_HUM_TARGET = "dryer/control/hum_target";
const char* TOPIC_SET_HUM_HOLD = "dryer/control/hum_hold";
const char* TOPIC_SET_RESTORE = "dryer/control/restore";
const char* TOPIC_SET_RESTORE_MAX = "dryer/control/restore_max";
const char* TOPIC_CLEAR_FAULT = "dryer/control/clear_fault";
const char* TOPIC_STATE_HUM_CTL = "dryer/state/hum_ctl";
const char* TOPIC_STATE_HUM_TARGET = "dryer/state/hum_target";
const char* TOPIC_STATE_HUM_HOLD = "dryer/state/hum_hold";
const char* TOPIC_STATE_RESTORE = "dryer/state/restore";
const char* TOPIC_STATE_RESTORE_MAX = "dryer/state/restore_max";
const char* TOPIC_STATE_FAULT = "dryer/state/fault";
const char* TOPIC_STATE_NOW = "dryer/state/time_now";

// ---------- 状态 ----------
bool safetyFault = false;           // 安全故障锁定（禁止加热）
bool faultNeedsManualClear = false; // 是否需要人工清除
String faultCode = "";
bool sensorHaveValid = false;
float sensorLastValid = NAN;
int sensorFailCount = 0;
int sensorGoodCount = 0;
unsigned long heatCheckStart = 0;
float heatCheckTemp = 0;
bool fanInterlockTripped = false;
unsigned long lastInterlockAlert = 0;

bool humCtlEnabled = false;
float humTargetPct = 15.0f;
int humHoldMin = 20;
unsigned long humBelowSince = 0;

bool restoreEnabled = false;
int powerLimitPct = 100;      // 最大加热功率(%)
const int HEATER_RATED_W = 100;  // PTC额定功率(W) @24V
bool clock12h = false;
int restoreMaxMin = 30;
bool restorePending = false;
long savedRem = 0;
uint32_t savedEpoch = 0;
unsigned long lastRunSave = 0;
bool runFlagSaved = false;

bool haDiscovery = true;
bool ntpStarted = false;
bool wdtActive = false;
unsigned long lastStatePublish = 0;
unsigned long lastEnhancedTick = 0;
int heaterPwmApplied = 0;
unsigned long lastPwmTime = 0;

// ---------- 看门狗 ----------
void watchdogStart() {
  esp_task_wdt_init(WDT_TIMEOUT_S, true);
  if (esp_task_wdt_add(NULL) == ESP_OK) wdtActive = true;
}

inline void watchdogFeed() {
  if (wdtActive) esp_task_wdt_reset();
}

// 加热器当前输出功率(%)
int heaterMaxPwm() {
  return (powerLimitPct * 255 + 50) / 100;
}

int heaterPowerW() {
  return (int)(ledcRead(HEATER_PWM_CHANNEL) * (unsigned long)HEATER_RATED_W / 255UL);
}

int heaterPowerPct() {
  return (int)(ledcRead(HEATER_PWM_CHANNEL) * 100UL / 255UL);
}

// ---------- NTP ----------
String clockText() {
  if (time(nullptr) <= 1700000000) return "";
  time_t now = time(nullptr);
  struct tm t;
  localtime_r(&now, &t);
  char buf[12];
  if (clock12h) {
    int h = t.tm_hour % 12;
    if (h == 0) h = 12;
    snprintf(buf, sizeof(buf), "%d:%02d%c", h, t.tm_min, t.tm_hour >= 12 ? 'P' : 'A');
  } else {
    snprintf(buf, sizeof(buf), "%02d:%02d", t.tm_hour, t.tm_min);
  }
  return String(buf);
}

void ntpBegin() {
  if (ntpStarted || apMode || WiFi.status() != WL_CONNECTED) return;
  configTzTime(NTP_TZ, "ntp.aliyun.com", "cn.pool.ntp.org", "pool.ntp.org");
  ntpStarted = true;
}

bool ntpSynced() {
  return time(nullptr) > 1700000000;
}

String nowString() {
  if (!ntpSynced()) return "";
  time_t now = time(nullptr);
  struct tm t;
  localtime_r(&now, &t);
  char buf[24];
  strftime(buf, sizeof(buf), "%Y-%m-%d %H:%M:%S", &t);
  return String(buf);
}

// ---------- 风扇 ----------
// 加热/烘干期间风扇占空比不得低于 FAN_MIN_PWM
int fanDuty() {
  int d = fanSpeed;
  if (d > 255) d = 255;
  if (currentState == DRYING || autotuneState != ATUNE_OFF || heaterActive) {
    if (d < FAN_MIN_PWM) d = FAN_MIN_PWM;
  }
  return d;
}

// ---------- 故障 ----------
bool faultFanNeeded() {
  return sensorHaveValid || faultCode != SENSOR_FAULT_CODE;
}

void enterFault(const char* code, const String& ch, bool manualClear) {
  if (safetyFault && faultCode == code) return;
  safetyFault = true;
  faultNeedsManualClear = faultNeedsManualClear || manualClear;
  faultCode = code;
  Serial.println(String("FAULT: ") + code);

  if (autotuneState != ATUNE_OFF) {
    autotuneState = ATUNE_OFF;
    heaterPID.SetOutputLimits(MIN_PWM, 255);
    heaterPID.SetTunings(Kp, Ki, Kd);
    heaterPID.SetMode(AUTOMATIC);
    currentState = STANDBY;
  }
  heaterActive = false;
  ledcWrite(HEATER_PWM_CHANNEL, 0);
  heaterPwmApplied = 0;
  if (currentState != STANDBY) stopDrying();

  if (faultFanNeeded()) {
    fanRunning = true;
    ledcWrite(FAN_PWM_CHANNEL, 255); // 保持风扇全速散热
  }
  setErrorMessage(code, ch);
  if (mqttEnabled && mqttClient.connected()) {
    mqttClient.publish(TOPIC_ALERTS, ch.c_str());
  }
}

bool clearSafetyFault(bool manual) {
  if (!safetyFault) return true;
  if (faultNeedsManualClear) {
    if (!manual) return false;
    if (!(currentTemp < ABS_MAX_RECOVER_TEMP)) return false; // 必须先降温
  }
  safetyFault = false;
  faultNeedsManualClear = false;
  heatCheckStart = 0;
  if (lastErrorMessage == faultCode) clearErrorMessage();
  faultCode = "";
  return true;
}

// ---------- 主传感器 ----------
void processMainSensor(float raw) {
  bool inSensorFault = safetyFault && faultCode == SENSOR_FAULT_CODE;
  bool ok = raw != DEVICE_DISCONNECTED_C && !isnan(raw) && raw > -50 && raw <= 125;
  // DS18B20 上电默认值 85.0 属于无效读数
  if (ok && raw == 85.0f && (!sensorHaveValid || sensorLastValid < 75.0f)) ok = false;
  if (ok && sensorHaveValid && !inSensorFault && fabsf(raw - sensorLastValid) > SENSOR_MAX_JUMP) ok = false;

  if (ok) {
    currentTemp = raw;
    sensorLastValid = raw;
    sensorHaveValid = true;
    sensorFailCount = 0;
    if (inSensorFault) {
      if (++sensorGoodCount >= SENSOR_RECOVER_COUNT) {
        sensorGoodCount = 0;
        clearSafetyFault(false);
      }
    } else {
      sensorGoodCount = 0;
    }
  } else {
    sensorGoodCount = 0;
    if (++sensorFailCount >= SENSOR_FAIL_LIMIT) {
      enterFault(SENSOR_FAULT_CODE, "出风口温度传感器异常，已停止加热", false);
    }
  }
}

// ---------- 设置持久化 ----------
void loadEnhancedSettings() {
  humCtlEnabled = preferences.getBool("humCtl", false);
  humTargetPct = preferences.getFloat("humTarget", 15.0f);
  humHoldMin = preferences.getInt("humHold", 20);
  restoreEnabled = preferences.getBool("restoreEn", false);
  clock12h = preferences.getBool("clock12", false);
  powerLimitPct = preferences.getInt("pwrMax", 100);
  if (powerLimitPct < 20 || powerLimitPct > 100) powerLimitPct = 100;
  restoreMaxMin = preferences.getInt("restoreMax", 30);
  haDiscovery = preferences.getBool("haDisc", true);
  if (!(humTargetPct >= 0 && humTargetPct <= 100)) humTargetPct = 15.0f;
  if (humHoldMin < 1 || humHoldMin > 600) humHoldMin = 20;
  if (restoreMaxMin < 1 || restoreMaxMin > 1440) restoreMaxMin = 30;

  // 断电恢复：仅在上电/欠压复位且开启恢复时才恢复；其他复位（看门狗、崩溃）一律不自动加热
  bool wasRunning = preferences.getBool("rs_run", false);
  if (wasRunning) {
    esp_reset_reason_t r = esp_reset_reason();
    bool powerLoss = (r == ESP_RST_POWERON || r == ESP_RST_BROWNOUT);
    if (restoreEnabled && powerLoss) {
      restorePending = true;
      savedRem = preferences.getInt("rs_rem", 0);
      savedEpoch = preferences.getUInt("rs_ep", 0);
    } else {
      preferences.putBool("rs_run", false);
    }
  }
}

void setHumCtl(bool on) {
  humCtlEnabled = on;
  humBelowSince = 0;
  preferences.putBool("humCtl", on);
}
void setHumTarget(float v) {
  if (!(v >= 0 && v <= 100)) return;
  humTargetPct = v;
  preferences.putFloat("humTarget", v);
}
void setHumHold(int m) {
  if (m < 1) m = 1;
  if (m > 600) m = 600;
  humHoldMin = m;
  preferences.putInt("humHold", m);
}
void setPowerLimit(int p) {
  if (p < 20) p = 20;
  if (p > 100) p = 100;
  powerLimitPct = p;
  preferences.putInt("pwrMax", p);
}
void setRestoreEnabled(bool on) {
  restoreEnabled = on;
  preferences.putBool("restoreEn", on);
}
void setRestoreMax(int m) {
  if (m < 1) m = 1;
  if (m > 1440) m = 1440;
  restoreMaxMin = m;
  preferences.putInt("restoreMax", m);
}

// ---------- 运行状态保存 / 恢复 ----------
void saveRunState() {
  preferences.putInt("rs_rem", (int)remainingTime);
  preferences.putUInt("rs_ep", ntpSynced() ? (uint32_t)time(nullptr) : 0);
  if (!runFlagSaved) {
    preferences.putBool("rs_run", true);
    runFlagSaved = true;
  }
  lastRunSave = millis();
}

void onDryingStarted() {
  humBelowSince = 0;
  saveRunState();
}

void onDryingStopped() {
  if (runFlagSaved || preferences.getBool("rs_run", false)) {
    preferences.putBool("rs_run", false);
  }
  runFlagSaved = false;
  humBelowSince = 0;
  heatCheckStart = 0;
}

void mqttAlert(const String& msg) {
  Serial.println(msg);
  if (mqttEnabled && mqttClient.connected()) mqttClient.publish(TOPIC_ALERTS, msg.c_str());
}

void handleRestore() {
  if (!restorePending) return;
  bool clockWait = savedEpoch != 0 && !ntpSynced() && millis() < 120000UL;
  if (clockWait) return;
  if (!sensorHaveValid && millis() < 10000UL) return;
  restorePending = false;

  if (safetyFault || !sensorHaveValid || currentState != STANDBY) {
    preferences.putBool("rs_run", false);
    mqttAlert("断电恢复失败：存在故障或传感器无效，保持待机");
    return;
  }
  long rem = savedRem;
  if (savedEpoch != 0 && ntpSynced()) {
    long outage = (long)((uint32_t)time(nullptr) - savedEpoch);
    if (outage < 0) outage = 0;
    if (outage > (long)restoreMaxMin * 60) {
      preferences.putBool("rs_run", false);
      mqttAlert("断电时间超过限制，未自动恢复烘干");
      return;
    }
    if (rem != -1234) rem -= outage;
  }
  if (rem != -1234 && rem <= 0) {
    preferences.putBool("rs_run", false);
    return;
  }
  runFlagSaved = true;
  startDrying();
  remainingTime = (int)rem;
  saveRunState();
  mqttAlert("断电恢复：已继续烘干");
}

// ---------- 湿度闭环 ----------
void handleHumidityLoop() {
  if (!humCtlEnabled || currentState != DRYING || autotuneState != ATUNE_OFF) {
    humBelowSince = 0;
    return;
  }
  if (!aht30Connected || !isfinite(aht30Humidity)) {
    humBelowSince = 0; // 传感器无效时退化为纯定时
    return;
  }
  if (millis() - dryingStartTime < HUM_MIN_RUN_MS) return;
  if (aht30Humidity <= humTargetPct) {
    if (humBelowSince == 0) humBelowSince = millis();
    if (millis() - humBelowSince >= (unsigned long)humHoldMin * 60000UL) {
      mqttAlert("湿度已达标(" + String(aht30Humidity, 1) + "%)，自动结束烘干");
      stopDrying();
    }
  } else {
    humBelowSince = 0;
  }
}

// ---------- 周期性安全检查（每次 loop 调用） ----------
void enhancedLoop() {
  unsigned long now = millis();

  // 绝对过温（独立于设定温度）
  bool overtemp = (sensorHaveValid && currentTemp > ABS_MAX_TEMP) ||
                  (chamberSensorConnected && isfinite(chamberTemp) && chamberTemp > ABS_MAX_TEMP);
  if (overtemp) {
    enterFault("Hard Overtemp", "温度超过绝对上限，已锁定加热，请检查后手动清除", true);
  }

  // 风扇联锁：风扇未达最小占空比时不允许加热
  if (ledcRead(HEATER_PWM_CHANNEL) > 0 && ledcRead(FAN_PWM_CHANNEL) < FAN_MIN_PWM) {
    ledcWrite(HEATER_PWM_CHANNEL, 0);
    heaterPwmApplied = 0;
    fanRunning = true;
    ledcWrite(FAN_PWM_CHANNEL, fanDuty() < FAN_MIN_PWM ? FAN_MIN_PWM : fanDuty());
    fanInterlockTripped = true;
    if (now - lastInterlockAlert > 60000UL) {
      lastInterlockAlert = now;
      mqttAlert("风扇联锁触发：风扇未运行，已关闭加热");
    }
  } else {
    fanInterlockTripped = false;
  }

  // 最终保护：任何路径输出超过功率上限都强制压回
  if ((int)ledcRead(HEATER_PWM_CHANNEL) > heaterMaxPwm()) ledcWrite(HEATER_PWM_CHANNEL, heaterMaxPwm());

  if (now - lastEnhancedTick < 1000) return;
  lastEnhancedTick = now;

  // 加热失效检测
  bool heating = currentState == DRYING && heaterActive && !safetyShutdown && !safetyFault &&
                 ledcRead(HEATER_PWM_CHANNEL) >= min((int)HEAT_FAIL_PWM, heaterMaxPwm() * 9 / 10) &&
                 (targetTemp - currentTemp) > HEAT_FAIL_ERR;
  if (!heating) {
    heatCheckStart = 0;
  } else if (heatCheckStart == 0 || (currentTemp - heatCheckTemp) >= HEAT_FAIL_MIN_RISE) {
    heatCheckStart = now;
    heatCheckTemp = currentTemp;
  } else if (now - heatCheckStart >= HEAT_FAIL_TIME_MS) {
    enterFault("Heating Failure", "持续满功率加热5分钟温度无明显上升，请检查加热器/风扇/传感器位置", true);
  }

  // 定期保存运行状态
  if (currentState == DRYING && autotuneState == ATUNE_OFF && now - lastRunSave >= RUN_SAVE_INTERVAL_MS) {
    saveRunState();
  }

  handleHumidityLoop();
  handleRestore();
  ntpBegin();
  watchdogFeed();
}

// ---------- MQTT ----------
static bool payloadOn(const char* m) {
  return strcasecmp(m, "ON") == 0 || strcasecmp(m, "TRUE") == 0 || strcmp(m, "1") == 0;
}

bool handleEnhancedMQTT(const char* topic, const char* msg) {
  if (!strcmp(topic, TOPIC_SET_HUM_CTL)) { setHumCtl(payloadOn(msg)); }
  else if (!strcmp(topic, TOPIC_SET_HUM_TARGET)) { setHumTarget(atof(msg)); }
  else if (!strcmp(topic, TOPIC_SET_HUM_HOLD)) { setHumHold(atoi(msg)); }
  else if (!strcmp(topic, TOPIC_SET_RESTORE)) { setRestoreEnabled(payloadOn(msg)); }
  else if (!strcmp(topic, TOPIC_SET_RESTORE_MAX)) { setRestoreMax(atoi(msg)); }
  else if (!strcmp(topic, TOPIC_CLEAR_FAULT)) { clearSafetyFault(true); }
  else return false;
  publishState();
  return true;
}

void enhancedMqttSubscribe() {
  mqttClient.subscribe(TOPIC_SET_HUM_CTL);
  mqttClient.subscribe(TOPIC_SET_HUM_TARGET);
  mqttClient.subscribe(TOPIC_SET_HUM_HOLD);
  mqttClient.subscribe(TOPIC_SET_RESTORE);
  mqttClient.subscribe(TOPIC_SET_RESTORE_MAX);
  mqttClient.subscribe(TOPIC_CLEAR_FAULT);
}

void publishEnhancedState() {
  char buf[16];
  mqttClient.publish(TOPIC_STATE_HUM_CTL, humCtlEnabled ? "ON" : "OFF");
  dtostrf(humTargetPct, 1, 1, buf);
  mqttClient.publish(TOPIC_STATE_HUM_TARGET, buf);
  itoa(humHoldMin, buf, 10);
  mqttClient.publish(TOPIC_STATE_HUM_HOLD, buf);
  mqttClient.publish(TOPIC_STATE_RESTORE, restoreEnabled ? "ON" : "OFF");
  itoa(restoreMaxMin, buf, 10);
  mqttClient.publish(TOPIC_STATE_RESTORE_MAX, buf);
  mqttClient.publish(TOPIC_STATE_FAULT, safetyFault ? "ON" : "OFF");
  if (ntpSynced()) mqttClient.publish(TOPIC_STATE_NOW, nowString().c_str());
}

static void discPublish(const char* comp, const char* objId, const char* uniqId, const char* name, const String& extra) {
  String topic = String("homeassistant/") + comp + "/amslite_dryer_001/" + objId + "/config";
  String p = String("{\"uniq_id\":\"") + uniqId + "\",\"name\":\"" + name + "\",\"avty_t\":\"" + TOPIC_AVAILABILITY +
             "\",\"dev\":{\"ids\":[\"amslite_dryer_001\"],\"name\":\"AMS Lite Dryer\",\"mf\":\"Custom\",\"mdl\":\"AMS Lite Dryer\",\"sw\":\"" +
             FIRMWARE_VERSION + "\"}," + extra + "}";
  mqttClient.publish(topic.c_str(), p.c_str(), true);
  mqttClient.loop();
}

static String sensorExtra(const char* stateTopic, const char* unit, const char* devCla, bool filterInvalid) {
  String s = String("\"stat_t\":\"") + stateTopic + "\"";
  if (unit && *unit) s += String(",\"unit_of_meas\":\"") + unit + "\"";
  if (devCla && *devCla) s += String(",\"dev_cla\":\"") + devCla + "\"";
  if (filterInvalid) s += ",\"val_tpl\":\"{{ none if value|float(0) < -1000 else value }}\"";
  return s;
}

static String numberExtra(const char* cmd, const char* stat, int mn, int mx, int step, const char* unit) {
  return String("\"cmd_t\":\"") + cmd + "\",\"stat_t\":\"" + stat + "\",\"min\":" + mn + ",\"max\":" + mx +
         ",\"step\":" + step + ",\"unit_of_meas\":\"" + unit + "\"";
}

static String switchExtra(const char* cmd, const char* stat) {
  return String("\"cmd_t\":\"") + cmd + "\",\"stat_t\":\"" + stat + "\",\"pl_on\":\"ON\",\"pl_off\":\"OFF\"";
}

static String buttonExtra(const char* cmd, const char* payload) {
  return String("\"cmd_t\":\"") + cmd + "\",\"pl_prs\":\"" + payload + "\"";
}

void publishDiscovery() {
  if (!haDiscovery) return;
  discPublish("sensor", "current_temp", "dryer_current_temp", "当前温度", sensorExtra(TOPIC_STATE_TEMP, "°C", "temperature", false));
  discPublish("sensor", "chamber_temp", "dryer_chamber_temp", "仓温", sensorExtra(TOPIC_STATE_CHAMBER_TEMP, "°C", "temperature", true));
  discPublish("sensor", "aht30_temp", "dryer_aht30_temp", "AHT30温度", sensorExtra(TOPIC_STATE_AHT30_TEMP, "°C", "temperature", true));
  discPublish("sensor", "aht30_humidity", "dryer_aht30_humidity", "AHT30湿度", sensorExtra(TOPIC_STATE_AHT30_HUMIDITY, "%", "humidity", true));
  discPublish("sensor", "remaining", "dryer_remaining", "剩余时间", sensorExtra(TOPIC_STATE_REMAINING, "s", "", true));
  discPublish("sensor", "status", "dryer_status", "运行状态", sensorExtra(TOPIC_STATE_STATUS, "", "", false));
  discPublish("sensor", "alert", "dryer_alert", "告警", sensorExtra(TOPIC_ALERTS, "", "", false));
  discPublish("binary_sensor", "fault", "dryer_fault", "安全故障",
              String("\"stat_t\":\"") + TOPIC_STATE_FAULT + "\",\"pl_on\":\"ON\",\"pl_off\":\"OFF\",\"dev_cla\":\"problem\"");
  discPublish("number", "set_temp", "dryer_set_temp", "设定温度", numberExtra(TOPIC_SET_TEMP, TOPIC_STATE_TARGET_TEMP, MIN_TEMP, MAX_TEMP, 5, "°C"));
  discPublish("number", "set_time", "dryer_set_time_ctl", "设定时间", numberExtra(TOPIC_SET_TIME, TOPIC_STATE_TIME, 0, 1440, 30, "min"));
  discPublish("number", "set_fan", "dryer_set_fan", "风速", numberExtra(TOPIC_SET_FAN, TOPIC_STATE_FAN, 40, 100, 5, "%"));
  discPublish("number", "hum_target", "dryer_hum_target", "湿度闭环目标", numberExtra(TOPIC_SET_HUM_TARGET, TOPIC_STATE_HUM_TARGET, 0, 60, 1, "%"));
  discPublish("number", "hum_hold", "dryer_hum_hold", "湿度达标保持时间", numberExtra(TOPIC_SET_HUM_HOLD, TOPIC_STATE_HUM_HOLD, 1, 240, 1, "min"));
  discPublish("number", "restore_max", "dryer_restore_max", "断电恢复最长间隔", numberExtra(TOPIC_SET_RESTORE_MAX, TOPIC_STATE_RESTORE_MAX, 1, 720, 1, "min"));
  discPublish("switch", "hum_ctl", "dryer_hum_ctl", "湿度闭环", switchExtra(TOPIC_SET_HUM_CTL, TOPIC_STATE_HUM_CTL));
  discPublish("switch", "restore", "dryer_restore", "断电恢复", switchExtra(TOPIC_SET_RESTORE, TOPIC_STATE_RESTORE));
  discPublish("switch", "auto_dry", "dryer_auto_dry", "湿度自动烘干", switchExtra(TOPIC_SET_AUTO_DRY_ENABLE, TOPIC_STATE_AUTO_DRY_ENABLE));
  discPublish("button", "start", "dryer_start", "开始", buttonExtra(TOPIC_POWER, "START"));
  discPublish("button", "stop", "dryer_stop", "停止", buttonExtra(TOPIC_STOP, "STOP"));
  discPublish("button", "clear_fault", "dryer_clear_fault", "清除故障", buttonExtra(TOPIC_CLEAR_FAULT, "CLEAR"));

  String opts = "\"CUSTOM\"";
  for (int i = 0; i < PRESET_COUNT; i++) opts += String(",\"") + PRESETS[i].name + "\"";
  discPublish("select", "mode", "dryer_mode", "材料模式",
              String("\"cmd_t\":\"") + TOPIC_SET_MODE + "\",\"stat_t\":\"" + TOPIC_STATE_MODE + "\",\"options\":[" + opts + "]");
}

// ---------- Web ----------
String enhancedJsonBody() {
  String j = "\"fault\":" + String(safetyFault ? "true" : "false");
  j += ",\"faultCode\":\"" + faultCode + "\"";
  j += ",\"fanInterlock\":" + String(fanInterlockTripped ? "true" : "false");
  j += ",\"ntpSynced\":" + String(ntpSynced() ? "true" : "false");
  j += ",\"time\":\"" + nowString() + "\"";
  j += ",\"clock12h\":" + String(clock12h ? "true" : "false");
  j += ",\"humCtl\":" + String(humCtlEnabled ? "true" : "false");
  j += ",\"powerLimit\":" + String(powerLimitPct);
  j += ",\"heaterPowerW\":" + String(heaterPowerW());
  j += ",\"humTarget\":" + String(humTargetPct, 1);
  j += ",\"humHoldMin\":" + String(humHoldMin);
  j += ",\"restoreEnabled\":" + String(restoreEnabled ? "true" : "false");
  j += ",\"restoreMaxMin\":" + String(restoreMaxMin);
  j += ",\"haDiscovery\":" + String(haDiscovery ? "true" : "false");
  return j;
}

void handleEnhancedSettings() {
  if (server.hasArg("humCtl")) setHumCtl(payloadOn(server.arg("humCtl").c_str()));
  if (server.hasArg("humTarget")) setHumTarget(server.arg("humTarget").toFloat());
  if (server.hasArg("humHold")) setHumHold(server.arg("humHold").toInt());
  if (server.hasArg("restore")) setRestoreEnabled(payloadOn(server.arg("restore").c_str()));
  if (server.hasArg("restoreMax")) setRestoreMax(server.arg("restoreMax").toInt());
  if (server.hasArg("haDisc")) {
    haDiscovery = payloadOn(server.arg("haDisc").c_str());
    preferences.putBool("haDisc", haDiscovery);
  }
  if (server.hasArg("powerLimit")) setPowerLimit(server.arg("powerLimit").toInt());
  if (server.hasArg("clock12")) {
    clock12h = payloadOn(server.arg("clock12").c_str());
    preferences.putBool("clock12", clock12h);
  }
  if (server.hasArg("clearFault")) clearSafetyFault(true);
  server.send(200, "application/json", "{" + enhancedJsonBody() + "}");
}
