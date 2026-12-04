#include    "handle-edt.h"

//------------------------------------------------------------------------------
//
//------------------------------------------------------------------------------
HandleEDT::HandleEDT(QObject *parent) : Device(parent)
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
void HandleEDT::slotHandleMove()
{
    pos += pos_ref - pos;

    pos = cut(pos, static_cast<int>(POS_RELEASE), static_cast<int>(POS_BRAKE));
}