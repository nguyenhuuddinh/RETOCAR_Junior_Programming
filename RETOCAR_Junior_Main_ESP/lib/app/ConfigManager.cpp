#include "ConfigManager.h"
#include <Preferences.h>
#include "TuningConfig.h"

Preferences prefs;

ConfigManager::ConfigManager() : m_isInitialized(false) {
}

void ConfigManager::begin() {
    prefs.begin("retocar", false); // "retocar" namespace, RW mode
    m_isInitialized = true;
    loadConfig();
}

void ConfigManager::loadDefaults() {
    config.velKp = VEL_PID_KP;
    config.velKi = VEL_PID_KI;
    config.velKd = VEL_PID_KD;
    
    config.lineKp = LINE_PID_KP;
    config.lineKi = LINE_PID_KI;
    config.lineKd = LINE_PID_KD;
    config.lineBaseSpeed = LINE_BASE_SPEED;
    
    config.headKp = HEADING_PID_KP;
    config.headKi = HEADING_PID_KI;
    config.headKd = HEADING_PID_KD;
}

void ConfigManager::loadConfig() {
    if (!m_isInitialized) return;
    
    // Đọc số byte đã lưu, nếu khác kích thước struct tức là chưa lưu lần nào hoặc struct thay đổi
    size_t storedSize = prefs.getBytesLength("sysConf");
    
    if (storedSize == sizeof(SystemConfig_t)) {
        prefs.getBytes("sysConf", &config, sizeof(SystemConfig_t));
    } else {
        loadDefaults();
        saveConfig();
    }
}

void ConfigManager::saveConfig() {
    if (!m_isInitialized) return;
    prefs.putBytes("sysConf", &config, sizeof(SystemConfig_t));
}
