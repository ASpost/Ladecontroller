#include <Arduino.h>
#include "lade_controller.h"

LadeController ladeController;

void setup() {
    ladeController.begin();
}

void loop() {
    ladeController.update();
}