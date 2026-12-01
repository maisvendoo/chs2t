#include    "chs2t-iocontroller.h"

#include    <core/get_module.h>
#include    <switcher-handler.h>

#include    <chs2t-km-handler.h>

//------------------------------------------------------------------------------
//
//------------------------------------------------------------------------------
CHS2tIOController::CHS2tIOController(QObject *parent) : IOController(parent)
{

}

//------------------------------------------------------------------------------
//
//------------------------------------------------------------------------------
CHS2tIOController::~CHS2tIOController()
{

}

//------------------------------------------------------------------------------
//
//------------------------------------------------------------------------------
void CHS2tIOController::init()
{
    IOController::init();

    for (auto cab_idx : {CAB1, CAB2})
    {
        for (size_t i = 0; i < LOCKED_NUM; ++i)
        {
            auto handler = control_handlers[cab_idx].getByKey1(locked_switcher_ids[i]);
            panel_switcher[cab_idx][i] = handler.value_or(nullptr);

            if (panel_switcher[cab_idx][i] != nullptr)
            {
                panel_switcher_init[cab_idx][i] = panel_switcher[cab_idx][i]->value;
            }
        }
    }
}

//------------------------------------------------------------------------------
//
//------------------------------------------------------------------------------
ControlHandler *CHS2tIOController::create_handler(QString type, QDomNode secNode, CfgReader &cfg)
{
    ControlHandler *ctrl_handler = nullptr;

    if (type == "KM21")
    {
        ctrl_handler = new HandlerKm21;
    }
    else
    {
        ctrl_handler = IOController::create_handler(type, secNode, cfg);
    }

    if (ctrl_handler != nullptr)
    {
        ctrl_handler->load_config(cfg, secNode);
    }

    return ctrl_handler;
}

//------------------------------------------------------------------------------
//
//------------------------------------------------------------------------------
void CHS2tIOController::step(float t, float dt, const std::vector<float> *server_signals)
{
    IOController::step(t, dt, server_signals);

    for (auto cab_idx : {CAB1, CAB2})
    {
        lockPanelSwitchers(cab_idx, server_signals);
    }
}

//------------------------------------------------------------------------------
//  Чтение состояния ключа панели из обратной связи сервера
//------------------------------------------------------------------------------
bool CHS2tIOController::isPanelKeyOn(int cab_idx, const std::vector<float> *server_signals) const
{
    if (server_signals == nullptr)
    {
        return false;
    }

    const uint16_t sig = panel_key_pos_signal[cab_idx];

    if (sig >= server_signals->size())
    {
        return false;
    }

    return (*server_signals)[sig] != 0.0f;
}

//------------------------------------------------------------------------------
//  Блокировка тумблеров панели: пока ключ не повёрнут, возвращаем
//  значения обработчиков к серверным (дефолтным), отменяя ввод
//------------------------------------------------------------------------------
void CHS2tIOController::lockPanelSwitchers(int cab_idx, const std::vector<float> *server_signals)
{
    if (isPanelKeyOn(cab_idx, server_signals))
    {
        return;
    }

    for (size_t i = 0; i < LOCKED_NUM; ++i)
    {
        ControlHandler *handler = panel_switcher[cab_idx][i];

        if (handler == nullptr)
        {
            continue;
        }

        // Возвращаем обработчик к стартовому значению из XML
        // (дефолты сверены с brakes-init.xml). getSignalValue() здесь
        // не годится: он отдаёт нормализованное 0.0-1.0 для анимаций,
        // а value хендлера — в единицах MinValue-MaxValue из конфига.
        handler->setValueIfChanged(panel_switcher_init[cab_idx][i]);
    }
}

GET_MODULE(CHS2tIOController)
