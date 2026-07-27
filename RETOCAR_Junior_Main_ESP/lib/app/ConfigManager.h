#ifndef CONFIG_MANAGER_H
#define CONFIG_MANAGER_H

#include "DataStructs.h"

class ConfigManager {
public:
    ConfigManager();
    void begin();
    
    void loadConfig();
    void saveConfig();
    void loadDefaults();
    
    SystemConfig_t config;
private:
    bool m_isInitialized;
};

#endif // CONFIG_MANAGER_H
