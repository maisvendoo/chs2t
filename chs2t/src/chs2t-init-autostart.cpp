#include    <chs2t.h>

#include    <automatic-train-stop.h>
#include    <pantograph.h>
#include    <protective-device.h>

//------------------------------------------------------------------------------
//
//------------------------------------------------------------------------------
bool CHS2T::initAutostartProgram(int cab_autostart_request)
{
    if (autoStartTimer->isStarted())
    {
        return false;
    }

    if ((cab_autostart_request != CAB1) && (cab_autostart_request != CAB2))
    {
        return false;
    }

    if (km21KR2[(cab_autostart_request == CAB1) ? CAB2 : CAB1].isReversHandle())
    {
        return false;
    }

    if (sw_panel[(cab_autostart_request == CAB1) ? CAB2 : CAB1].isKey())
    {
        return false;
    }

    if (!epk[cab_autostart_request]->isKeyAllowed())
    {
        return false;
    }

    autostart_cab = cab_autostart_request;
    km21KR2[autostart_cab].insertReversHandle(true);
    sw_panel[autostart_cab].insertKey(true);
    epk[autostart_cab]->insertKey(true);

    // Синхронизируем vc_inputs с фактическим состоянием на старте программы,
    // чтобы IOController не боролся с шагами slotAutostart
    const int cab = autostart_cab;
    initClientInputSignal(cab, IO_REVERS_POS, km21KR2[cab].getReversHandlePos());
    initClientInputSignal(cab, IO_REVERS_PRESENCE, km21KR2[cab].isReversHandle() ? 1.0f : 0.0f);

    initClientInputSignal(cab, IO_SWITCHER_PANT_FWD, sw_panel[cab].getSwitcherPosition(CHS2tSwitchers::PANT_FWD));
    initClientInputSignal(cab, IO_SWITCHER_PANT_BWD, sw_panel[cab].getSwitcherPosition(CHS2tSwitchers::PANT_BWD));
    initClientInputSignal(cab, IO_SWITCHER_FAST_SW,  sw_panel[cab].getSwitcherPosition(CHS2tSwitchers::FAST_SW));
    initClientInputSignal(cab, IO_SWITCHER_COMPR_1,  sw_panel[cab].getSwitcherPosition(CHS2tSwitchers::COMPR_1));
    initClientInputSignal(cab, IO_SWITCHER_COMPR_2,  sw_panel[cab].getSwitcherPosition(CHS2tSwitchers::COMPR_2));
    initClientInputSignal(cab, IO_SWITCHER_FANS,     sw_panel[cab].getSwitcherPosition(CHS2tSwitchers::FANS));
    initClientInputSignal(cab, IO_SWITCHER_BLINDS,   sw_panel[cab].getSwitcherPosition(CHS2tSwitchers::BLINDS));

    initClientInputSignal(cab, IO_PANEL_KEY_TURN,     sw_panel[cab].isKeyOn() ? 1.0f : 0.0f);
    initClientInputSignal(cab, IO_PANEL_KEY_PRESENCE, sw_panel[cab].isKey() ? 1.0f : 0.0f);

    initClientInputSignal(cab, IO_EPK_KEY_TURN,     epk[cab]->isKeyOn() ? 1.0f : 0.0f);
    initClientInputSignal(cab, IO_EPK_KEY_PRESENCE, epk[cab]->isKey() ? 1.0f : 0.0f);

    km21KR2[CAB1].setControl();
    km21KR2[CAB2].setControl();
    epk[CAB1]->setControl();
    epk[CAB2]->setControl();

    // Отцепляем IOController на время программы, чтобы он не боролся с шагами
    sw_panel[CAB1].setIOControl(nullptr, 0);
    sw_panel[CAB2].setIOControl(nullptr, 0);
    km21KR2[CAB1].setIOControl(nullptr, 0);
    km21KR2[CAB2].setIOControl(nullptr, 0);

    return true;
}

//------------------------------------------------------------------------------
//
//------------------------------------------------------------------------------
void CHS2T::switcherController(SwitcherControl *sw, uint16_t ref_pos)
{
    uint16_t cur_pos = sw->getPosition();

    if (cur_pos < ref_pos)
    {
        sw->incPos();
    }

    if (cur_pos > ref_pos)
    {
        sw->decPos();
    }
}

//------------------------------------------------------------------------------
//
//------------------------------------------------------------------------------
void CHS2T::slotAutostart()
{
   // Разблокируем панель кулачковых переключателей
    if (!sw_panel[autostart_cab].isKeyOn())
    {
        sw_panel[autostart_cab].setKeyOn(true);
        return;
    }

    // Поднимаем задние рога (по ходу движения)
    if (UpPantograph((autostart_cab == CAB1) ? PANT2 : PANT1, autostart_cab))
    {
        return;
    }

    // Поднимаем передние рога (по ходу движения)
    if (UpPantograph((autostart_cab == CAB1) ? PANT1 : PANT2, autostart_cab))
    {
        return;
    }

    // Включаем БВ
    if (!bv->getState())
    {
        if (sw_panel[autostart_cab].getSwitcherPtr(CHS2tSwitchers::FAST_SW)->getPosition() != CHS2tSwitchers::FAST_SW_ON)
        {
            switcherController(sw_panel[autostart_cab].getSwitcherPtr(CHS2tSwitchers::FAST_SW), CHS2tSwitchers::FAST_SW_ON);
        }

        return;
    }
    else
    {
        switcherController(sw_panel[autostart_cab].getSwitcherPtr(CHS2tSwitchers::FAST_SW), CHS2tSwitchers::FAST_SW_WORK);
    }

    // Включаем компрессор 1
    if (sw_panel[autostart_cab].getSwitcherPtr(CHS2tSwitchers::COMPR_1)->getPosition() != CHS2tSwitchers::COMPR_AUTO)
    {
        switcherController(sw_panel[autostart_cab].getSwitcherPtr(CHS2tSwitchers::COMPR_1), CHS2tSwitchers::COMPR_AUTO);

        return;
    }

    // Включаем компрессор 2
    if (sw_panel[autostart_cab].getSwitcherPtr(CHS2tSwitchers::COMPR_2)->getPosition() != CHS2tSwitchers::COMPR_AUTO)
    {
        switcherController(sw_panel[autostart_cab].getSwitcherPtr(CHS2tSwitchers::COMPR_2), CHS2tSwitchers::COMPR_AUTO);

        return;
    }

    // Включаем мотор-вентиляторы
    if (sw_panel[autostart_cab].getSwitcherPtr(CHS2tSwitchers::FANS)->getPosition() != CHS2tSwitchers::FANS_AUTO)
    {
        switcherController(sw_panel[autostart_cab].getSwitcherPtr(CHS2tSwitchers::FANS), CHS2tSwitchers::FANS_AUTO);

        return;
    }

    // Жалюзи - автомат
    if (sw_panel[autostart_cab].getSwitcherPtr(CHS2tSwitchers::BLINDS)->getPosition() != CHS2tSwitchers::AUTO_BLINDS)
    {
        switcherController(sw_panel[autostart_cab].getSwitcherPtr(CHS2tSwitchers::BLINDS), CHS2tSwitchers::AUTO_BLINDS);

        return;
    }

    // Включаем ЭПК
    if (!epk[autostart_cab]->isKeyOn())
    {
        epk[autostart_cab]->setKeyOn(true);
        return;
    }

    // Проверка бдительности
    if (!rb[autostart_cab][RBS].getState())
    {
        rb[autostart_cab][RBS].set();
        return;
    }

    rb[autostart_cab][RBS].reset();

    // Переводим реверс вперед
    km21KR2[autostart_cab].setReversHandlePos(1);

    sw_panel[CAB1].setControl(&pressed_keys_by_cabine[CAB1]);
    sw_panel[CAB2].setControl(&pressed_keys_by_cabine[CAB2]);
    km21KR2[CAB1].setControl(&pressed_keys_by_cabine[CAB1]);
    km21KR2[CAB2].setControl(&pressed_keys_by_cabine[CAB2]);
    epk[CAB1]->setControl(&pressed_keys_by_cabine[CAB1]);
    epk[CAB2]->setControl(&pressed_keys_by_cabine[CAB2]);

    // Возвращаем управление IOController
    sw_panel[CAB1].setIOControl(&vc_inputs, CAB1);
    sw_panel[CAB2].setIOControl(&vc_inputs, CAB2);
    km21KR2[CAB1].setIOControl(&vc_inputs, CAB1);
    km21KR2[CAB2].setIOControl(&vc_inputs, CAB2);

    autoStartTimer->stop();

    // Синхронизируем vc_inputs с фактическим состоянием после автозапуска
    const int cab = autostart_cab;

    // Реверсор
    initClientInputSignal(cab, IO_REVERS_POS, km21KR2[cab].getReversHandlePos());
    initClientInputSignal(cab, IO_REVERS_PRESENCE, km21KR2[cab].isReversHandle() ? 1.0f : 0.0f);

    // Тумблеры панели
    initClientInputSignal(cab, IO_SWITCHER_PANT_FWD, sw_panel[cab].getSwitcherPosition(CHS2tSwitchers::PANT_FWD));
    initClientInputSignal(cab, IO_SWITCHER_PANT_BWD, sw_panel[cab].getSwitcherPosition(CHS2tSwitchers::PANT_BWD));
    initClientInputSignal(cab, IO_SWITCHER_FAST_SW,  sw_panel[cab].getSwitcherPosition(CHS2tSwitchers::FAST_SW));
    initClientInputSignal(cab, IO_SWITCHER_COMPR_1,  sw_panel[cab].getSwitcherPosition(CHS2tSwitchers::COMPR_1));
    initClientInputSignal(cab, IO_SWITCHER_COMPR_2,  sw_panel[cab].getSwitcherPosition(CHS2tSwitchers::COMPR_2));
    initClientInputSignal(cab, IO_SWITCHER_FANS,     sw_panel[cab].getSwitcherPosition(CHS2tSwitchers::FANS));
    initClientInputSignal(cab, IO_SWITCHER_BLINDS,   sw_panel[cab].getSwitcherPosition(CHS2tSwitchers::BLINDS));

    // Ключ панели
    initClientInputSignal(cab, IO_PANEL_KEY_TURN,     sw_panel[cab].isKeyOn() ? 1.0f : 0.0f);
    initClientInputSignal(cab, IO_PANEL_KEY_PRESENCE, sw_panel[cab].isKey() ? 1.0f : 0.0f);

    // Ключ ЭПК
    initClientInputSignal(cab, IO_EPK_KEY_TURN,     epk[cab]->isKeyOn() ? 1.0f : 0.0f);
    initClientInputSignal(cab, IO_EPK_KEY_PRESENCE, epk[cab]->isKey() ? 1.0f : 0.0f);

    if (auto_start_autopilot)
    {
        autopilot_switcher[autostart_cab].set();
        initClientInputSignal(autostart_cab, IO_AUTOPILOT, 1.0f);
    }
}

//------------------------------------------------------------------------------
//
//------------------------------------------------------------------------------
bool CHS2T::UpPantograph(int pant_idx, int cab_idx)
{
    int sw_idx = CHS2tSwitchers::PANT_FWD;

    if (pant_idx == PANT1)
    {
        sw_idx = (cab_idx == CAB1) ? CHS2tSwitchers::PANT_FWD : CHS2tSwitchers::PANT_BWD;
    }
    else
    {
        sw_idx = (cab_idx == CAB1) ? CHS2tSwitchers::PANT_BWD : CHS2tSwitchers::PANT_FWD;
    }

    if (!pantographs[pant_idx]->isUp())
    {
        if (sw_panel[cab_idx].getSwitcherPtr(sw_idx)->getPosition() != CHS2tSwitchers::PANT_ON)
        {
            if (!lock_pant_sw[pant_idx])
                switcherController(sw_panel[cab_idx].getSwitcherPtr(sw_idx), CHS2tSwitchers::PANT_ON);
        }
        else
        {
            switcherController(sw_panel[cab_idx].getSwitcherPtr(sw_idx), CHS2tSwitchers::PANT_UP);
            lock_pant_sw[pant_idx] = true;
        }

        return true;
    }

    return false;
}

//------------------------------------------------------------------------------
//
//------------------------------------------------------------------------------
bool CHS2T::DownPantograph(int pant_idx, int cab_idx)
{
    int sw_idx = CHS2tSwitchers::PANT_FWD;

    if (pant_idx == PANT1)
    {
        sw_idx = (cab_idx == CAB1) ? CHS2tSwitchers::PANT_FWD : CHS2tSwitchers::PANT_BWD;
    }
    else
    {
        sw_idx = (cab_idx == CAB1) ? CHS2tSwitchers::PANT_BWD : CHS2tSwitchers::PANT_FWD;
    }

    if (!pantographs[pant_idx]->isDown())
    {
        switcherController(sw_panel[cab_idx].getSwitcherPtr(sw_idx), CHS2tSwitchers::PANT_DOWN);
        return true;
    }
    else
    {
        lock_pant_sw[pant_idx] = false;
    }

    return false;
}
