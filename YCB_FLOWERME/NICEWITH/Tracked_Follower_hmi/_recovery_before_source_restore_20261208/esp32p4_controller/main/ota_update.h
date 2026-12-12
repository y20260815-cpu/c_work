#pragma once

#include "esp_err.h"

namespace OtaUpdate {
esp_err_t loadBootMode(bool &maintenance);
esp_err_t start();
void showScreen(bool maintenance);
void requestFromSettings();
bool requested();
void setDriveReady(bool ready);
bool restartDue();
esp_err_t restartIntoUpdate();
void finishBoot(bool healthy);
}
