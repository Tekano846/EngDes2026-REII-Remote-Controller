#pragma once
#include "esp_err.h"
#define ESP_RETURN_ON_ERROR(call,tag,msg) do { int rc=(call); if(rc!=ESP_OK) return rc; } while(0)
