#include    "chs2t-iocontroller.h"

#include    <core/get_module.h>
#include    <switcher-handler.h>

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
        }
    }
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

        // Серверное значение (дефолт при заблокированной панели)
        const float server_value = handler->getSignalValue();

        // Возвращаем обработчик к серверному значению, отменяя ввод
        handler->setValueIfChanged(server_value);
    }
}

GET_MODULE(CHS2tIOController)
