#include    "chs2t.h"

#include    "handle-edt.h"

//------------------------------------------------------------------------
//
//------------------------------------------------------------------------
void CHS2T::initControl(const QString &modules_dir, const QString &custom_cfg_dir)
{
    (void) modules_dir;
    (void) custom_cfg_dir;

    for (auto cab_idx : {CAB1, CAB2})
    {
        // Контроллер машиниста
        km21KR2[cab_idx].setIOControl(&vc_inputs, cab_idx);

        // Панель переключателей
        sw_panel[cab_idx].setIOControl(&vc_inputs, cab_idx);
    }

    // Первоначально ключ панели переключателей вставлен в первой кабине
    sw_panel[CAB1].insertKey(true);
}
