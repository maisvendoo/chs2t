#include    <chs2t-km-handler.h>

#include    <cmath>
#include    <algorithm>

//------------------------------------------------------------------------------
//
//------------------------------------------------------------------------------
HandlerKm21::HandlerKm21(QObject *parent) : SwitcherHandler(parent)
{
    params.resize(NUM_PARAMS);
    params[PARAM_PRESSED]   = 0.0f;
    params[PARAM_FIELDWEAK] = 0.0f;
}

//------------------------------------------------------------------------------
//
//------------------------------------------------------------------------------
bool HandlerKm21::load_config(CfgReader &cfg, QDomNode secNode)
{
    SwitcherHandler::load_config(cfg, secNode);

    params.resize(NUM_PARAMS);
    params[PARAM_PRESSED]   = 0.0f;
    params[PARAM_FIELDWEAK] = 0.0f;

    double tmp = 0.0;

    if (cfg.getDouble(secNode, "HoldAutoSetDelay", tmp))
        hold_autoset_delay = static_cast<float>(tmp);

    if (cfg.getDouble(secNode, "HoldAutoResetDelay", tmp))
        hold_autoreset_delay = static_cast<float>(tmp);

    return true;
}

//------------------------------------------------------------------------------
//
//------------------------------------------------------------------------------
int HandlerKm21::clampCommand(int cmd) const
{
    return std::clamp(cmd, -2, 2);
}

//------------------------------------------------------------------------------
//
//------------------------------------------------------------------------------
bool HandlerKm21::isNonFixed(int cmd) const
{
    return (cmd == KM_CMD_SET) || (cmd == KM_CMD_RESET) || (cmd == KM_CMD_AUTOSET);
}

//------------------------------------------------------------------------------
//
//------------------------------------------------------------------------------
void HandlerKm21::setCommand(int cmd, bool send_it)
{
    value = static_cast<float>(clampCommand(cmd));

    if (send_it)
    {
        sendControlSignal();
    }
}

//------------------------------------------------------------------------------
//
//------------------------------------------------------------------------------
void HandlerKm21::sendState()
{
    params[PARAM_PRESSED]   = m_pressed ? 1.0f : 0.0f;
    params[PARAM_FIELDWEAK] = static_cast<float>(m_field_weak);
    sendControlSignal();
}

//------------------------------------------------------------------------------
//
//------------------------------------------------------------------------------
void HandlerKm21::pressHandle()
{
    m_pressed = true;
    m_field_weak = 1;
    setCommand(KM_CMD_0, false);
    sendState();
}

//------------------------------------------------------------------------------
//
//------------------------------------------------------------------------------
void HandlerKm21::processMouseInput(uint32_t button, bool is_pressed)
{
    // Клик колёсиком: опустить штурвал и включить первый шунт
    if (button == CTRL_MIDDLE_MOUSE_BUTTON)
    {
        if (is_pressed)
        {
            pressHandle();
        }

        return;
    }

    // ЛКМ
    if (button == getButtonCode(incButtonName))
    {
        if (is_pressed)
        {
            auto_reset_locked = false;

            if (m_pressed)
            {
                m_field_weak = std::min(m_field_weak + 1, 5);
                sendState();
            }
            else
            {
                setCommand(KM_CMD_SET);
            }

            lmb_hold = true;
            lmb_hold_time = 0.0f;
        }
        else
        {
            lmb_hold = false;

            // Если отпустили, не доходя до автонабора - пружинный возврат
            if (!auto_reset_locked)
            {
                setCommand(KM_CMD_0);
            }
        }

        return;
    }

    // ПКМ
    if (button == getButtonCode(decButtonName))
    {
        if (is_pressed)
        {
            auto_reset_locked = false;

            if (m_pressed)
            {
                m_field_weak = std::max(m_field_weak - 1, 0);

                // При обнулении шунтов - подъём штурвала
                if (m_field_weak == 0)
                {
                    m_pressed = false;
                }

                sendState();
            }
            else
            {
                setCommand(KM_CMD_RESET);
            }

            rmb_hold = true;
            rmb_hold_time = 0.0f;
        }
        else
        {
            rmb_hold = false;

            // Автосброс зафиксирован - оставляем; иначе пружинный возврат
            if (!auto_reset_locked)
            {
                setCommand(KM_CMD_0);
            }
        }

        return;
    }
}

//------------------------------------------------------------------------------
//
//------------------------------------------------------------------------------
void HandlerKm21::processKeyInput(const std::set<uint16_t> &pressed_keys)
{
    const bool isShift   = isKeyModifier(pressed_keys, "Shift");
    const bool isControl = isKeyModifier(pressed_keys, "Ctrl");

    // Удержание клавиши команды - чтобы пружинный возврат (в step) не сбрасывал
    cmd_key_held = getKeyState(pressed_keys, keyCodeInc)
                || getKeyState(pressed_keys, keyCodeDec)
                || getKeyState(pressed_keys, KEY_Q)
                || getKeyState(pressed_keys, KEY_E);

    // Быстрый сброс: Ctrl+D -> командный вал и вал ОП в 0
    if (getKeyState(pressed_keys, keyCodeDec) && isControl)
    {
        auto_reset_locked = false;
        m_pressed = false;
        m_field_weak = 0;
        setCommand(KM_CMD_0, false);
        sendState();
        return;
    }

    // A - набор или шунт вверх
    if (getKeyState(pressed_keys, keyCodeInc))
    {
        auto_reset_locked = false;

        if (isShift)
        {
            m_field_weak = std::min(m_field_weak + 1, 5);
            m_pressed = (m_field_weak > 0);
            sendState();
        }
        else
        {
            // Командная клавиша - выходим из режима шунтов
            m_pressed = false;
            m_field_weak = 0;
            setCommand(KM_CMD_SET, false);
            sendState();
        }

        return;
    }

    // D - сброс или шунт вниз
    if (getKeyState(pressed_keys, keyCodeDec))
    {
        auto_reset_locked = false;

        if (isShift)
        {
            m_field_weak = std::max(m_field_weak - 1, 0);

            if (m_field_weak == 0)
            {
                m_pressed = false;
            }

            sendState();
        }
        else
        {
            m_pressed = false;
            m_field_weak = 0;
            setCommand(KM_CMD_RESET, false);
            sendState();
        }

        return;
    }

    // Q - автонабор (+2)
    if (getKeyState(pressed_keys, KEY_Q))
    {
        auto_reset_locked = false;
        m_pressed = false;
        m_field_weak = 0;
        setCommand(KM_CMD_AUTOSET, false);
        sendState();
        return;
    }

    // E - автосброс (-2) с фиксацией до следующего клика/клавиши
    if (getKeyState(pressed_keys, KEY_E))
    {
        auto_reset_locked = true;
        m_pressed = false;
        m_field_weak = 0;
        setCommand(KM_CMD_AUTORESET, false);
        sendState();
        return;
    }
}

//------------------------------------------------------------------------------
//
//------------------------------------------------------------------------------
void HandlerKm21::step(float t, float dt)
{
    (void) t;

    // ----- Взаимные механические блокировки -----

    // Нейтральный реверсор => главный и вал ОП принудительно в 0
    if (m_reverser_neutral)
    {
        if ((value != 0.0f) || m_pressed || (m_field_weak != 0))
        {
            m_pressed = false;
            m_field_weak = 0;
            setCommand(KM_CMD_0, false);
            sendState();
        }
    }
    // Вдавленный штурвал (вал ОП) => командный вал принудительно в 0
    else if (m_pressed && (value != 0.0f))
    {
        setCommand(KM_CMD_0);
    }

    const float dts = (dt > 0.0f) ? dt : 0.0f;

    // Удержание ЛКМ -> автонабор
    if (lmb_hold)
    {
        lmb_hold_time += dts;

        if ((lmb_hold_time > hold_autoset_delay) && (static_cast<int>(value) != KM_CMD_AUTOSET))
        {
            setCommand(KM_CMD_AUTOSET);
        }
    }

    // Удержание ПКМ >1с -> автосброс с фиксацией
    if (rmb_hold)
    {
        rmb_hold_time += dts;

        if ((rmb_hold_time > hold_autoreset_delay) && !auto_reset_locked)
        {
            auto_reset_locked = true;
            setCommand(KM_CMD_AUTORESET);
        }
    }

    // Пружинный возврат из нефиксированных положений (если ничего не держим,
    // не зафиксирован автосброс и не зажата клавиша команды)
    if (!m_pressed && !lmb_hold && !rmb_hold && !auto_reset_locked && !cmd_key_held)
    {
        if (isNonFixed(static_cast<int>(value)))
        {
            setCommand(KM_CMD_0);
        }
    }
}

//------------------------------------------------------------------------------
//
//------------------------------------------------------------------------------
QString HandlerKm21::getState() const
{
    return SwitcherHandler::getState()
        + QString(" | Штурвал %1 %2 | Шунт %3")
            .arg(static_cast<int>(value))
            .arg(m_pressed ? "(опуш.)" : "(поднят)")
            .arg(m_field_weak);
}
