void DE3A8() {
  t1 = millis();
  gyroTurnPID(-80, 140, 8);
  while ((millis() - t1) < 500) {
    Fuzzy_balance(7500);
    LEDOFF;
    t = millis();
  }
  OFF;
  while (x == 0) {
    PID_controlB_fast(0);
    if ((millis() - t) > 500 && count() == 0) {
      x++;
      OFF;
    }
  }
  t1 = millis();
  gyroTurnPID(80, 140, 8);
  while ((millis() - t1) < 500) {
    Fuzzy_balance(7500);
    LEDOFF;
    t = millis();
  }
  OFF;
  x = 0;
}

void DE1A3() {
  t1 = millis();
  gyroTurnPID(80, 140, 8);
  while ((millis() - t1) < 500) {
    Fuzzy_balance(7500);
    LEDOFF;
    t = millis();
  }
  OFF;

  while (x == 0) {
    PID_controlB_fast(0);
    if ((millis() - t) > 300 && count() == 0) {
      x++;
      OFF;
    }
  }
  x = 0;
}
void DE6A2() {
  while (x == 0) {
    PID_controlB_fast(0);
    if ((millis() - t) > 300 && count() == 0) {
      x++;
      OFF;
    }
  }
  x = 0;
}


void DE9A6() {
  t1 = millis();
  gyroTurnPID(-80, 140, 8);
  while ((millis() - t1) < 500) {
    Fuzzy_balance(7500);
    LEDOFF;
    t = millis();
  }
  OFF;
  while (x == 0) {
    PID_controlB_fast(0);
    if ((millis() - t) > 800 && count() == 0) {
      x++;
      forward_brake_fast(-20, -20);
      delay(2);
      OFF;
      t = millis();
      gyroTurnPID(-80, 140, 8);
      while ((millis() - t1) < 500) {
        Fuzzy_balance(7500);
        LEDOFF;
        t = millis();
      }
      OFF;
    }
  }
  x = 0;
}



void DE8A9() {
  while (x == 0) {
    PID_controlB_fast(0);
    if ((millis() - t) > 250 && count() == 0) {
      x++;
      forward_brake_fast(-20, -20);
      delay(2);
      OFF;
    }
  }
  x = 0;
}


void DE7A8() {
  while (x == 0) {
    PID_controlB_fast(0);
    if ((millis() - t) > 220 && count() > 4) {
      x++;
      forward_brake_fast(-20, -20);
      delay(2);
      OFF;
      t = millis();
    }
  }
  x = 0;
}
void DE7A2() {

  t1 = millis();
  gyroTurnPID(-80, 140, 8);
  while ((millis() - t1) < 500) {
    Fuzzy_balance(7500);
    LEDOFF;
  }
  t = millis();
  while (x == 0) {
    PID_controlB_fast(0);
    if ((millis() - t) > 300 && count() == 0) {
      x++;
      forward_brake_fast(-20, -20);
      delay(2);
      OFF;
      t = millis();
    }
  }

  x = 0;
}
void DE4A7() {
  t1 = millis();
  gyroTurnPID(80, 140, 8);
  while ((millis() - t1) < 500) {
    Fuzzy_balance(7500);
    LEDOFF;
  }
  t = millis();
  while (x == 0) {
    PID_controlB_fast(0);
    if ((millis() - t) > 120 && count() > 4) {
      x++;
      forward_brake_fast(-20, -20);
      delay(2);
      OFF;
      t = millis();
    }
  }

  x = 0;
}

void DE1A4() {
  while (x == 0) {
    PID_controlB_fast(0);
    if ((millis() - t) > 500 && count() == 0) {
      OFF;
      forward_brake_fast(-20, -20);
      delay(2);
      LEDON;
      x = 1;
      OFF;
    }
  }

  x = 0;
}
