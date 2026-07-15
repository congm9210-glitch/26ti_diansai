#include "menu.h"
#include "key.h"
#include "oled.h"
#include "motor.h"

static void menu_show_cursor(int8_t selection)
{
    OLED_ShowString(0, 0, (u8 *) " ", 16);
    OLED_ShowString(0, 16, (u8 *) " ", 16);
    OLED_ShowString(0, 32, (u8 *) " ", 16);
    OLED_ShowString(0, 48, (u8 *) " ", 16);
    OLED_ShowString(0, (uint8_t) ((selection - 1) * 16), (u8 *) "*", 16);
    OLED_Refresh();
}

int8_t menu1(void)
{
    int8_t selection = 1;

    key_reset();
    OLED_Clear();
    OLED_ShowString(16, 0, (u8 *) "MODE1", 16);
    OLED_ShowString(16, 16, (u8 *) "MODE2", 16);
    OLED_ShowString(16, 32, (u8 *) "MODE3", 16);
    OLED_ShowString(16, 48, (u8 *) "MODE4", 16);
    menu_show_cursor(selection);

    while (1) {
        if (Key1 != 0) {
            Key1 = 0;
            selection++;
            if (selection > 4) {
                selection = 1;
            }
            menu_show_cursor(selection);
        }

        if (Key2 != 0) {
            Key2 = 0;
            return selection;
        }
    }
}
void menu_xunji(void)
{
    int8_t selection = 1;
    uint8_t running = 0U;

    key_reset();
    OLED_Clear();
    OLED_ShowString(16, 0, (u8 *) "STOP", 16);
    OLED_ShowString(16, 16, (u8 *) "START", 16);
    OLED_ShowString(16, 32, (u8 *) "K3 BACK", 16);
    OLED_ShowString(16, 48, (u8 *) "IDLE", 16);
    menu_show_cursor(selection);

    while (1) {
        if (Key1 != 0) {
            Key1 = 0;
            selection++;
            if (selection > 2) {
                selection = 1;
            }
            menu_show_cursor(selection);
        }

        if (Key2 != 0) {
            Key2 = 0;
            if (selection == 1) {
                stop_xunji();
                running = 0U;
            } else {
                start_xunji();
                running = 1U;
            }

            OLED_ShowString(16, 48, (u8 *) "        ", 16);
            if (running != 0U) {
                OLED_ShowString(16, 48, (u8 *) "RUNNING", 16);
            } else {
                OLED_ShowString(16, 48, (u8 *) "STOPPED", 16);
            }
            OLED_Refresh();
        }

        if (Key3 != 0) {
            Key3 = 0;
            stop_xunji();
            return;
        }
    }
}
