#ifndef     CHS2T_IO_CONTROLLER_H
#define     CHS2T_IO_CONTROLLER_H

#include    <io-controller.h>

//------------------------------------------------------------------------------
//  Модуль обработки ввода пользователя ЧС2т на базе IOController.
//  Наследует всю стандартную логику обработчиков (Toggle/Button/Switcher/Axis).
//------------------------------------------------------------------------------
class CHS2tIOController : public IOController
{
    Q_OBJECT

public:

    CHS2tIOController(QObject *parent = nullptr);

    ~CHS2tIOController() override;

    void init() override;

    void step(float t, float dt, const std::vector<float> *server_signals) override;

private:

    enum
    {
        CAB1 = 0,
        CAB2 = 1,
        CABS_NUM
    };

    ControlHandler *create_handler(QString type, QDomNode secNode, CfgReader &cfg) override;

    /// ID тумблеров панели, блокируемых ключом (порядок — как switcher_io_ids)
    static constexpr uint16_t locked_switcher_ids[] =
    {
        307, // EPB
        303, // COMPR_1
        300, // PANT_FWD
        302, // FAST_SW
        305, // FANS
        304, // COMPR_2
        301, // PANT_BWD
        306  // BLINDS
    };

    static constexpr size_t LOCKED_NUM = sizeof(locked_switcher_ids) / sizeof(locked_switcher_ids[0]);

    /// SignalID состояния поворота ключа панели (isKeyOn) по кабинам
    /// CAB1_SWITCHERS_PANEL_KEY_POS = 77, CAB2 = 177 (см. chs2t-signals.h)
    static constexpr uint16_t panel_key_pos_signal[CABS_NUM] = {77, 177};

    /// Обработчики блокируемых тумблеров [кабина][тумблер]
    ControlHandler *panel_switcher[CABS_NUM][LOCKED_NUM] = {};

    /// Стартовые значения обработчиков (дефолты из XML), к ним прибиваем
    float panel_switcher_init[CABS_NUM][LOCKED_NUM] = {};

    /// Хендлер реверсора (ID 320) и главного контроллера (ID 352) по кабинам
    ControlHandler *revers_handle[CABS_NUM] = {nullptr, nullptr};
    ControlHandler *main_handle[CABS_NUM]   = {nullptr, nullptr};

    /// Хендлеры наличия/поворота извлекаемых органов управления
    ControlHandler *revers_presence[CABS_NUM]      = {nullptr, nullptr}; // 321
    ControlHandler *panel_key_presence[CABS_NUM]   = {nullptr, nullptr}; // 318
    ControlHandler *panel_key_turn[CABS_NUM]       = {nullptr, nullptr}; // 317
    ControlHandler *epk_presence[CABS_NUM]         = {nullptr, nullptr}; // 323
    ControlHandler *epk_turn[CABS_NUM]             = {nullptr, nullptr}; // 322

    /// Последнее разрешённое положение реверсора (для фиксации при тяге)
    float saved_reverser[CABS_NUM] = {0.0f, 0.0f};

    void lockPanelSwitchers(int cab_idx, const std::vector<float> *server_signals);

    /// Взаимные механические блокировки реверсора и главного контроллера
    void lockReversMain(int cab_idx);

    /// Блокировка извлечения органа, пока он не в нейтрали/выключен
    void lockExtraction(int cab_idx);

    bool isPanelKeyOn(int cab_idx, const std::vector<float> *server_signals) const;
};

#endif // CHS2T_IO_CONTROLLER_H
