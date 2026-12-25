#pragma once

#include "esp_err.h"

namespace OtaUpdate {
esp_err_t loadBootMode(bool &maintenance);
esp_err_t prepareNetwork();
esp_err_t start(bool maintenance = true);
void showScreen(bool maintenance);
void requestFromSettings();
bool settingsVisible();
bool requested();
void setCanPaused(bool paused);
bool restartDue();
esp_err_t restartIntoUpdate();
void finishBoot(bool healthy);
}
