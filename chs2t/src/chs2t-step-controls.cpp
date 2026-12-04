#include    "chs2t.h"

#include    <automatic-train-stop.h>
#include    <brake-crane.h>
#include    <loco-crane.h>
#include    <pneumo-shutoff-valve.h>
#include    <pneumo-combine-crane.h>
#include    <pneumo-anglecock.h>
#include    <pneumo-hose.h>
#include    <pneumo-hose-epb.h>
#include    <coupling-operating-rod.h>
#include    <train-horn.h>
#include    <sanding-system.h>

#include    <handle-edt.h>

#include    <cmath>

//------------------------------------------------------------------------------
//
//------------------------------------------------------------------------------
void CHS2T::stepControls(const double& t, const double& dt)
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

    int active_cab = (km21KR2[CAB2].isReversHandle()) ? CAB2 : CAB1;

    // Общий слот для cab-независимых контролов (концевые краны, рукава)
    const size_t shared_cab = vc_inputs.size() - 1;

    if (vc_inputs.getBool(active_cab, IO_AUTOSTART) && initAutostartProgram(active_cab))
    {
        autoStartTimer->start();
        initClientInputSignal(active_cab, IO_AUTOSTART, 0.0f);
        return;
    }

    if (vc_inputs.getBool(active_cab, IO_AUTOSTOP) && initAutostopProgram(active_cab))
    {
        autoStopTimer->start();
        initClientInputSignal(active_cab, IO_AUTOSTOP, 0.0f);
        return;
    }

    for (size_t cab_idx : {CAB1, CAB2})
    {
        if (vc_inputs.contains(cab_idx, IO_CRANE_395))
        {
            int brake_crane_pos = static_cast<int>(std::lround(vc_inputs.getValue(cab_idx, IO_CRANE_395)));
            brake_crane[cab_idx]->setHandlePosition(brake_crane_pos);
        }

        if (vc_inputs.contains(cab_idx, IO_CRANE_254))
        {
            double pos = vc_inputs.getValue(cab_idx, IO_CRANE_254);
            loco_crane[cab_idx]->release(false);
            loco_crane[cab_idx]->setHandlePosition(pos);
        }

        sw_panel[cab_idx].step(t, dt);

        auto setButton = [&](TriggerControl &btn, uint16_t io_id)
        {
            if (vc_inputs.contains(cab_idx, io_id))
            {
                if (vc_inputs.getBool(cab_idx, io_id))
                    btn.set();
                else
                    btn.reset();
            }
        };

        setButton(button_svistok[cab_idx], IO_SVISTOK);
        setButton(button_tifon[cab_idx], IO_TIFON);
        setButton(button_sand[cab_idx], IO_SAND);
        setButton(button_loco_release[cab_idx], IO_LOCO_RELEASE);
        setButton(button_sbros_cpc[cab_idx], IO_SBROS_CPC);

        // Проброс состояния кнопок в устройства (как в ВЛ60)
        horn[cab_idx]->setSvistokOn(button_svistok[cab_idx].getState());
        horn[cab_idx]->setTifonOn(button_tifon[cab_idx].getState());

        if (vc_inputs.contains(cab_idx, IO_EPK_KEY_TURN))
        {
            epk[cab_idx]->setKeyOn(vc_inputs.getBool(cab_idx, IO_EPK_KEY_TURN));
        }

        if (vc_inputs.contains(cab_idx, IO_EPK_KEY_PRESENCE))
        {
            epk[cab_idx]->insertKey(vc_inputs.getBool(cab_idx, IO_EPK_KEY_PRESENCE));
        }

        setButton(rb[cab_idx][RBS], IO_RBS);
        setButton(rb[cab_idx][RB1], IO_RB1);
        setButton(rb[cab_idx][RBP], IO_RBP);

        if (vc_inputs.contains(cab_idx, IO_SHUNTING_MODE))
        {
            if (vc_inputs.getBool(cab_idx, IO_SHUNTING_MODE))
                shunting_mode_switcher[cab_idx].set();
            else
                shunting_mode_switcher[cab_idx].reset();
        }

        if (vc_inputs.contains(cab_idx, IO_AUTOPILOT))
        {
            if (vc_inputs.getBool(cab_idx, IO_AUTOPILOT))
                autopilot_switcher[cab_idx].set();
            else
                autopilot_switcher[cab_idx].reset();
        }

        if (vc_inputs.contains(cab_idx, IO_EDT_HANDLE))
        {
            handleEDT[cab_idx]->setPosition(static_cast<int>(std::lround(vc_inputs.getValue(cab_idx, IO_EDT_HANDLE))));
        }

        if (vc_inputs.contains(cab_idx, IO_SHUTOFF_CRANE))
        {
            if (vc_inputs.getBool(cab_idx, IO_SHUTOFF_CRANE))
                shutoff_crane[cab_idx]->open();
            else
                shutoff_crane[cab_idx]->close();
        }

        if (vc_inputs.contains(cab_idx, IO_COMBINE_CRANE))
        {
            combine_crane[cab_idx]->setCombineCranePosition(static_cast<int>(std::lround(vc_inputs.getValue(cab_idx, IO_COMBINE_CRANE))));
        }
    }

    // Концевые краны магистралей
    if (vc_inputs.getBool(shared_cab, IO_ANGLECOCK_BP_FWD)) anglecock_bp_fwd->open();
    else anglecock_bp_fwd->close();

    if (vc_inputs.getBool(shared_cab, IO_ANGLECOCK_BP_BWD)) anglecock_bp_bwd->open();
    else anglecock_bp_bwd->close();

    if (vc_inputs.getBool(shared_cab, IO_ANGLECOCK_FL_FWD)) anglecock_fl_fwd->open();
    else anglecock_fl_fwd->close();

    if (vc_inputs.getBool(shared_cab, IO_ANGLECOCK_FL_BWD)) anglecock_fl_bwd->open();
    else anglecock_fl_bwd->close();

    // Рукава магистралей
    hose_bp_fwd->setExternalState(static_cast<int>(std::round(vc_inputs.getValue(shared_cab, IO_HOSE_BP_FWD))));
    hose_bp_bwd->setExternalState(static_cast<int>(std::round(vc_inputs.getValue(shared_cab, IO_HOSE_BP_BWD))));
    hose_fl_fwd->setExternalState(static_cast<int>(std::round(vc_inputs.getValue(shared_cab, IO_HOSE_FL_FWD))));
    hose_fl_bwd->setExternalState(static_cast<int>(std::round(vc_inputs.getValue(shared_cab, IO_HOSE_FL_BWD))));

    // Расцепные рычаги сцепных устройств (общие, не привязаны к кабинам)
    if (vc_inputs.getBool(shared_cab, IO_OPER_ROD_FIX_FWD))
        oper_rod_fwd->setExternalState(-1.0);
    else
        oper_rod_fwd->setExternalState(vc_inputs.getValue(shared_cab, IO_OPER_ROD_FWD));

    if (vc_inputs.getBool(shared_cab, IO_OPER_ROD_FIX_BWD))
        oper_rod_bwd->setExternalState(-1.0);
    else
        oper_rod_bwd->setExternalState(vc_inputs.getValue(shared_cab, IO_OPER_ROD_BWD));

    // Песок: система одна на локомотив, кнопки — по кабинам
    sand_system->setSandDeliveryOn(button_sand[CAB1].getState() || button_sand[CAB2].getState());
}
