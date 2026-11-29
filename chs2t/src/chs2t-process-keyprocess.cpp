#include    "chs2t.h"

#include    <automatic-train-stop.h>
#include    <brake-crane.h>
#include    <loco-crane.h>

#include    <handle-edt.h>

#include    <cmath>

//------------------------------------------------------------------------------
//
//------------------------------------------------------------------------------
void CHS2T::keyProcess(const simulator_time_t& t, const double& dt)
{
    // Не допускаем двух ключей в электропневматических клапанах автостопа
    epk[CAB2]->allowKey(!(epk[CAB1]->isKey()));
    epk[CAB1]->allowKey(!(epk[CAB2]->isKey()));

    // Не допускаем двух ключей в панелях переключателей
    sw_panel[CAB2].allowKey(!(sw_panel[CAB1].isKey()));
    sw_panel[CAB1].allowKey(!(sw_panel[CAB2].isKey()));

    // Не допускаем двух реверсивных рукояток в контроллерах машиниста
    km21KR2[CAB2].allowReversHandle(!(km21KR2[CAB1].isReversHandle()));
    km21KR2[CAB1].allowReversHandle(!(km21KR2[CAB2].isReversHandle()));

    // Автозапуск и автовыключение
    if (autoStartTimer->isStarted() || autoStopTimer->isStarted())
    {
        return;
    }

    // Активная кабина (там, где вставлена реверсивная рукоятка)
    int active_cab = (km21KR2[CAB2].isReversHandle()) ? CAB2 : CAB1;

    // Автозапуск
    if (vc_inputs.getBool(active_cab, IO_AUTOSTART) && initAutostartProgram(active_cab))
    {
        autoStartTimer->start();
        return;
    }

    // Автовыключение
    if (vc_inputs.getBool(active_cab, IO_AUTOSTOP) && initAutostopProgram(active_cab))
    {
        autoStopTimer->start();
        return;
    }

    for (size_t cab_idx : {CAB1, CAB2})
    {
        // Управляем краном, учитывая возможное наличие внешнего пульта
        if (vc_inputs.contains(cab_idx, IO_CRANE_395))
        {
            int brake_crane_pos = static_cast<int>(std::lround(vc_inputs.getValue(cab_idx, IO_CRANE_395)));
            brake_crane[cab_idx]->setHandlePosition(brake_crane_pos);
        }
        else if (control_signals.analogSignal[CS_BRAKE_CRANE].is_active)
        {
            int brake_crane_pos = static_cast<int>(control_signals.analogSignal[CS_BRAKE_CRANE].cur_value);
            brake_crane[cab_idx]->setHandlePosition(brake_crane_pos);
        }
        else
        {
            brake_crane[cab_idx]->setControl(&pressed_keys_by_cabine[cab_idx]);
        }

        // Управляем краном, учитывая возможное наличие внешнего пульта
        if (vc_inputs.contains(cab_idx, IO_CRANE_254))
        {
            double pos = vc_inputs.getValue(cab_idx, IO_CRANE_254);
            loco_crane[cab_idx]->release(false);
            loco_crane[cab_idx]->setHandlePosition(pos);
        }
        else if (control_signals.analogSignal[CS_LOCO_CRANE].is_active)
        {
            double pos = 0.0;

            if (static_cast<bool>(control_signals.analogSignal[CS_RELEASE_VALVE].cur_value))
            {
                loco_crane[cab_idx]->release(true);
                pos = -1.0;
            }
            else
            {
                loco_crane[cab_idx]->release(false);
                pos = control_signals.analogSignal[CS_LOCO_CRANE].cur_value;
            }

            loco_crane[cab_idx]->setHandlePosition(pos);
        }
        else
        {
            loco_crane[cab_idx]->setControl(&pressed_keys_by_cabine[cab_idx]);
        }

        sw_panel[cab_idx].step(t.simulation_seconds, dt);

        // Кнопки через IOController
        auto applyButton = [&](TriggerControl &btn, uint16_t io_id)
        {
            if (vc_inputs.contains(cab_idx, io_id))
            {
                if (vc_inputs.getBool(cab_idx, io_id))
                    btn.set();
                else
                    btn.reset();
            }
            else
                btn.step();
        };

        applyButton(button_svistok[cab_idx], IO_SVISTOK);
        applyButton(button_tifon[cab_idx], IO_TIFON);
        applyButton(button_sand[cab_idx], IO_SAND);
        applyButton(button_loco_release[cab_idx], IO_LOCO_RELEASE);
        applyButton(button_sbros_cpc[cab_idx], IO_SBROS_CPC);

        // EDT через IOController
        if (vc_inputs.contains(cab_idx, IO_EDT_BRAKE) || vc_inputs.contains(cab_idx, IO_EDT_RELEASE))
        {
            bool brake  = vc_inputs.getBool(cab_idx, IO_EDT_BRAKE);
            bool release = vc_inputs.getBool(cab_idx, IO_EDT_RELEASE);

            if (brake)
                handleEDT[cab_idx]->setExternalPos(HandleEDT::POS_BRAKE);
            else if (release)
                handleEDT[cab_idx]->setExternalPos(HandleEDT::POS_RELEASE);
            else
                handleEDT[cab_idx]->setExternalPos(HandleEDT::POS_HOLD);
        }
        else
        {
            handleEDT[cab_idx]->setControl(&pressed_keys_by_cabine[cab_idx]);
        }

        // Ключ ЭПК
        if (vc_inputs.contains(cab_idx, IO_EPK_KEY_TURN))
        {
            epk[cab_idx]->setKeyOn(vc_inputs.getBool(cab_idx, IO_EPK_KEY_TURN));
        }

        if (vc_inputs.contains(cab_idx, IO_EPK_KEY_PRESENCE))
        {
            epk[cab_idx]->insertKey(vc_inputs.getBool(cab_idx, IO_EPK_KEY_PRESENCE));
        }

        // РБС — внешний пульт имеет приоритет над IOController
        if (control_signals.analogSignal[CS_RBS].is_active)
        {
            if (static_cast<bool>(control_signals.analogSignal[CS_RBS].cur_value))
                rb[cab_idx][RBS].set();
            else
                rb[cab_idx][RBS].reset();
        }
        else
        {
            applyButton(rb[cab_idx][RBS], IO_RBS);
        }
        applyButton(rb[cab_idx][RB1], IO_RB1);
        applyButton(rb[cab_idx][RBP], IO_RBP);

        // Маневровый режим через IOController
        if (vc_inputs.contains(cab_idx, IO_SHUNTING_MODE))
        {
            if (vc_inputs.getBool(cab_idx, IO_SHUNTING_MODE))
                shunting_mode_switcher[cab_idx].set();
            else
                shunting_mode_switcher[cab_idx].reset();
        }
        else
            shunting_mode_switcher[cab_idx].step();

        // Автопилот через IOController
        if (vc_inputs.contains(cab_idx, IO_AUTOPILOT))
        {
            if (vc_inputs.getBool(cab_idx, IO_AUTOPILOT))
                autopilot_switcher[cab_idx].set();
            else
                autopilot_switcher[cab_idx].reset();
        }
        else
            autopilot_switcher[cab_idx].step();
    }
}
