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

        // Реверсор (320) и главный контроллер (352)
        auto rev = control_handlers[cab_idx].getByKey1(320);
        revers_handle[cab_idx] = rev.value_or(nullptr);

        auto main = control_handlers[cab_idx].getByKey1(352);
        main_handle[cab_idx] = main.value_or(nullptr);

        // Наличие/поворот извлекаемых органов
        revers_presence[cab_idx]    = control_handlers[cab_idx].getByKey1(321).value_or(nullptr);
        panel_key_presence[cab_idx] = control_handlers[cab_idx].getByKey1(318).value_or(nullptr);
        panel_key_turn[cab_idx]     = control_handlers[cab_idx].getByKey1(317).value_or(nullptr);
        epk_presence[cab_idx]       = control_handlers[cab_idx].getByKey1(323).value_or(nullptr);
        epk_turn[cab_idx]           = control_handlers[cab_idx].getByKey1(322).value_or(nullptr);

        if (revers_handle[cab_idx] != nullptr)
        {
            saved_reverser[cab_idx] = revers_handle[cab_idx]->value;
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
        lockReversMain(cab_idx);
        lockExtraction(cab_idx);
    }
}

//------------------------------------------------------------------------------
//  Блокировка извлечения органа, пока он не в нейтрали/выключен.
//  Модель уже отказывается извлекать; здесь возвращаем хендлеру наличие
//  значение «вставлено», чтобы клиент не показывал и не шлёт попытку извлечения.
//------------------------------------------------------------------------------
void CHS2tIOController::lockExtraction(int cab_idx)
{
    // Реверсор: извлечение только при положении 0
    if (revers_presence[cab_idx] != nullptr && revers_handle[cab_idx] != nullptr)
    {
        if (revers_presence[cab_idx]->toInt() == 0 && revers_handle[cab_idx]->toInt() != 0)
        {
            revers_presence[cab_idx]->setValueIfChanged(1.0f);
        }
    }

    // Ключ панели: извлечение только при неповёрнутом ключе
    if (panel_key_presence[cab_idx] != nullptr && panel_key_turn[cab_idx] != nullptr)
    {
        if (panel_key_presence[cab_idx]->toInt() == 0 && panel_key_turn[cab_idx]->toInt() != 0)
        {
            panel_key_presence[cab_idx]->setValueIfChanged(1.0f);
        }
    }

    // Ключ ЭПК: извлечение только при выключенном ключе
    if (epk_presence[cab_idx] != nullptr && epk_turn[cab_idx] != nullptr)
    {
        if (epk_presence[cab_idx]->toInt() == 0 && epk_turn[cab_idx]->toInt() != 0)
        {
            epk_presence[cab_idx]->setValueIfChanged(1.0f);
        }
    }
}

//------------------------------------------------------------------------------
//  Взаимные механические блокировки реверсора и главного контроллера
//------------------------------------------------------------------------------
void CHS2tIOController::lockReversMain(int cab_idx)
{
    if (revers_handle[cab_idx] == nullptr || main_handle[cab_idx] == nullptr)
    {
        return;
    }

    // Реверсор в нейтрали => главный и вал ОП принудительно в 0 (запрет тяги)
    const bool rev_neutral = (revers_handle[cab_idx]->toInt() == 0);
    HandlerKm21 *main_km = static_cast<HandlerKm21 *>(main_handle[cab_idx]);
    main_km->setReverserNeutral(rev_neutral);

    // Главный не в 0 или вал ОП активен => фиксируем положение реверсора
    const bool main_active = (main_handle[cab_idx]->toInt() != 0) || main_km->isFieldWeakActive();

    if (main_active)
    {
        revers_handle[cab_idx]->setValueIfChanged(saved_reverser[cab_idx]);
    }
    else
    {
        saved_reverser[cab_idx] = revers_handle[cab_idx]->value;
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
