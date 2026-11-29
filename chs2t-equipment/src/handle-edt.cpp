#include    "handle-edt.h"
#include    "hardware-signals.h"
#include    <vehicle-control-signals-container.h>

//------------------------------------------------------------------------------
//
//------------------------------------------------------------------------------
HandleEDT::HandleEDT(QObject *parent) : Device(parent)
  , brakeKey(0)
  , releaseKey(0)
  , pos(POS_RELEASE)
  , pos_ref(pos)
  , control_signal(0.0)
{
    std::fill(K.begin(), K.end(), 0.0);

    connect(&motionTimer, &Timer::process, this, &HandleEDT::slotHandleMove);
    motionTimer.setTimeout(0.1);
    motionTimer.firstProcess(true);
    motionTimer.start();
}

//------------------------------------------------------------------------------
//
//------------------------------------------------------------------------------
HandleEDT::~HandleEDT()
{

}

//------------------------------------------------------------------------------
//
//------------------------------------------------------------------------------
void HandleEDT::preStep(state_vector_t &Y, double t)
{
    (void) Y;
    (void) t;

    if (iocontrols && iocontrols->contains(iocontrol_cab, 334))
    {
        int edt_pos = static_cast<int>(std::lround(iocontrols->getValue(iocontrol_cab, 334)));
        pos_ref = edt_pos;
        motionTimer.step(t, 0.1);
    }
    else if (pressed_keys)
    {
        stepKeysControl(t, _dt);
    }

    switch (pos)
    {
    case POS_RELEASE:

        control_signal = 0.0;
        break;

    case POS_HOLD:

        control_signal = -1.0;
        break;

    case POS_BRAKE:

        control_signal = 1.0;
        break;
    }
}

//------------------------------------------------------------------------------
//
//------------------------------------------------------------------------------
void HandleEDT::ode_system(const state_vector_t &Y,
                           state_vector_t &dYdt,
                           double t)
{
    Q_UNUSED(Y)
    Q_UNUSED(dYdt)
    Q_UNUSED(t)
}

//------------------------------------------------------------------------------
//
//------------------------------------------------------------------------------
void HandleEDT::load_config(CfgReader &cfg)
{
    QString secName = "Device";

    for (size_t i = 1; i < K.size(); ++i)
    {
        QString coeff = QString("K%1").arg(i);
        cfg.getDouble(secName, coeff, K[i]);
    }
}

//------------------------------------------------------------------------------
//
//------------------------------------------------------------------------------
void HandleEDT::setIOControl(const VehiclesControlSignalsContainer *inputs, size_t cab_idx)
{
    iocontrols = inputs;
    iocontrol_cab = cab_idx;
}

//------------------------------------------------------------------------------
//
//------------------------------------------------------------------------------
void HandleEDT::stepKeysControl(double t, double dt)
{
    if (iocontrols && iocontrols->contains(iocontrol_cab, 334))
        return;

    _dt = dt;

    if (getKeyState(pressed_keys, brakeKey))
    {
        pos_ref = POS_BRAKE;
    }
    else
    {
        if (getKeyState(pressed_keys, releaseKey))
        {
            pos_ref = POS_RELEASE;
        }
        else
        {
            if (pos == POS_BRAKE)
                pos_ref = POS_HOLD;
            else
                pos_ref = pos;
        }
    }

    motionTimer.step(t, dt);
}

//------------------------------------------------------------------------------
//
//------------------------------------------------------------------------------
void HandleEDT::stepExternalControl(double t, double dt)
{
    (void) t;
    (void) dt;

    if (!control_signals)
        return;

    if (control_signals->analogSignal[EDT_BRAKE].is_active &&
        control_signals->analogSignal[EDT_RELEASE].is_active    )
    {
        if (static_cast<bool>(control_signals->analogSignal[EDT_BRAKE].cur_value))
        {
            pos_ref = POS_BRAKE;
        }

        else if (static_cast<bool>(control_signals->analogSignal[EDT_RELEASE].cur_value))
        {
            pos_ref = POS_RELEASE;
        }

        else
        {
            pos_ref = POS_HOLD;
        }
    }
}

//------------------------------------------------------------------------------
//
//------------------------------------------------------------------------------
void HandleEDT::slotHandleMove()
{
    pos += pos_ref - pos;

    pos = cut(pos, static_cast<int>(POS_RELEASE), static_cast<int>(POS_BRAKE));
}
