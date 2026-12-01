#ifndef     CHS2T_KM_HANDLER_H
#define     CHS2T_KM_HANDLER_H

#include    <switcher-handler.h>

//------------------------------------------------------------------------------
//  Параметры главного контроллера КМ-21КР2 (NumParams = 2)
//------------------------------------------------------------------------------
enum
{
    PARAM_PRESSED,      // 1.0 - штурвал опущен (режим шунтов), 0.0 - поднят
    PARAM_FIELDWEAK,    // позиция ослабления поля 0..5
    NUM_PARAMS
};

//------------------------------------------------------------------------------
//  Командные позиции штурвала (value)
//------------------------------------------------------------------------------
enum
{
    KM_CMD_AUTORESET = -2,  // автосброс (фиксируется до следующего клика)
    KM_CMD_RESET     = -1,  // сброс (нефикс.)
    KM_CMD_0         =  0,
    KM_CMD_SET       =  1,  // набор (нефикс.)
    KM_CMD_AUTOSET   =  2   // автонабор (нефикс.)
};

//------------------------------------------------------------------------------
//  Кастомный обработчик главного контроллера КМ-21КР2.
//  Управление мышью:
//    ЛКМ короткий  -> +1 позиция; удержание -> автонабор.
//    ПКМ короткий  -> -1 позиция; удержание >1с -> автосброс с фиксацией.
//    Клик СКМ      -> опустить штурвал и включить 1-й шунт.
//    В режиме шунтов: ЛКМ/ПКМ двигают шунты; при 0 шунтов штурвал поднимается.
//------------------------------------------------------------------------------
class HandlerKm21 : public SwitcherHandler
{
public:

    HandlerKm21(QObject *parent = nullptr);

    virtual bool load_config(CfgReader &cfg, QDomNode secNode) override;

    virtual void processKeyInput(const std::set<uint16_t> &pressed_keys) override;

    virtual void processMouseInput(uint32_t button, bool is_pressed) override;

    virtual void step(float t, float dt) override;

    QString getState() const override;

    /// Механическая блокировка: нейтральный реверсор запрещает тягу и ОП
    void setReverserNeutral(bool neutral)
    {
        m_reverser_neutral = neutral;
    }

    /// Вал ослабления поля активен (штурвал опущен)
    bool isFieldWeakActive() const
    {
        return m_pressed;
    }

private:

    /// Штурвал опущен (режим шунтов)
    bool m_pressed = false;

    /// Реверсор в нейтрали (запрет тяги и ослабления поля)
    bool m_reverser_neutral = false;

    /// Позиция ослабления поля 0..5
    int m_field_weak = 0;

    /// Удержания кнопок мыши
    bool lmb_hold = false;
    float lmb_hold_time = 0.0f;
    bool rmb_hold = false;
    float rmb_hold_time = 0.0f;

    /// Удержание клавиши команды (A/D/Q/E) - подавляет пружинный возврат
    bool cmd_key_held = false;

    /// Фиксация автосброса до любого следующего клика
    bool auto_reset_locked = false;

    /// Импульс командной позиции (для отправки короткого клика)
    int  pulse_cmd = KM_CMD_0;
    float pulse_timer = 0.0f;

    float hold_autoset_delay = 2.0f;   // задержка перехода ЛКМ-удержание в автонабор
    float hold_autoreset_delay = 2.0f; // задержка ПКМ-удержание до автосброса

    void setCommand(int cmd, bool send_it = true);

    void sendState();

    void pressHandle();

    int  clampCommand(int cmd) const;

    bool isNonFixed(int cmd) const;
};

#endif // CHS2T_KM_HANDLER_H
