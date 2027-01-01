#include    "switchers-panel.h"
#include    <cmath>
#include    <array>
#include    <vehicle-control-signals-container.h>

//------------------------------------------------------------------------------
//  ID контроллов IOController для тумблеров панели (по порядковому индексу панели)
//------------------------------------------------------------------------------
namespace
{
    const std::array<uint16_t, 13> switcher_io_ids =
    {
        307, // EPB
        303, // COMPR_1
        300, // PANT_FWD
        302, // FAST_SW
        305, // FANS
        304, // COMPR_2
        301, // PANT_BWD
        306, // BLINDS
        308, // CAB_LIGHT
        309, // BUFLIGHT_L
        310, // BUFLIGHT_R
        311, // SPOTLIGHT
        312, // EDT
    };

    // ID контроллов ключа блокировки пульта
    constexpr uint16_t panel_key_turn_id     = 317;
    constexpr uint16_t panel_key_presence_id = 318;
}

//------------------------------------------------------------------------------
//
//------------------------------------------------------------------------------
CHS2tSwitchers::CHS2tSwitchers(QObject *parent) : Device(parent)
{
    init();
}

//------------------------------------------------------------------------------
//
//------------------------------------------------------------------------------
CHS2tSwitchers::~CHS2tSwitchers()
{

}

//------------------------------------------------------------------------------
//
//------------------------------------------------------------------------------
void CHS2tSwitchers::setIOControl(const VehiclesControlSignalsContainer *inputs, size_t cab_idx)
{
    iocontrols = inputs;
    iocontrol_cab = cab_idx;
}

//------------------------------------------------------------------------------
//
//------------------------------------------------------------------------------
void CHS2tSwitchers::allowKey(bool allow)
{
    is_key_allowed = allow;
}

//------------------------------------------------------------------------------
//
//------------------------------------------------------------------------------
bool CHS2tSwitchers::isKeyAllowed() const
{
    return is_key_allowed;
}

//------------------------------------------------------------------------------
//
//------------------------------------------------------------------------------
void CHS2tSwitchers::insertKey(bool insert)
{
    insert = insert && is_key_allowed;

    if (insert)
    {
        is_key.set();
    }
    else
    {
        if (!isKeyOn())
        {
            is_key.reset();
        }
    }
}

//------------------------------------------------------------------------------
//
//------------------------------------------------------------------------------
bool CHS2tSwitchers::isKey() const
{
    return is_key.getState();
}

//------------------------------------------------------------------------------
//
//------------------------------------------------------------------------------
void CHS2tSwitchers::setKeyOn(bool state)
{
    if (state)
    {
        if (isKey())
        {
            key_state.set();
        }
    }
    else
    {
        if (isSwitchersOff())
        {
            key_state.reset();
        }
    }
}

//------------------------------------------------------------------------------
//
//------------------------------------------------------------------------------
bool CHS2tSwitchers::isKeyOn() const
{
    return key_state.getState();
}

//------------------------------------------------------------------------------
//
//------------------------------------------------------------------------------
bool CHS2tSwitchers::setSwitcherInitPosition(size_t switcher_idx, std::uint16_t position)
{
    return switchers[switcher_idx].setInitPosition(position);
}

//------------------------------------------------------------------------------
//
//------------------------------------------------------------------------------
bool CHS2tSwitchers::setSwitcherPosition(size_t switcher_idx, std::uint16_t position)
{
    return switchers[switcher_idx].setPosition(position);
}

//------------------------------------------------------------------------------
//
//------------------------------------------------------------------------------
std::uint16_t CHS2tSwitchers::getSwitcherNumPositions(size_t switcher_idx) const
{
    return switchers[switcher_idx].getNumPositions();
}

//------------------------------------------------------------------------------
//
//------------------------------------------------------------------------------
std::uint16_t CHS2tSwitchers::getSwitcherPosition(size_t switcher_idx) const
{
    return switchers[switcher_idx].getPosition();
}

//------------------------------------------------------------------------------
//
//------------------------------------------------------------------------------
float CHS2tSwitchers::getSwitcherHandlePosition(size_t switcher_idx) const
{
    return switchers[switcher_idx].getHandlePosition();
}

//------------------------------------------------------------------------------
//
//------------------------------------------------------------------------------
bool CHS2tSwitchers::isSwitched(size_t switcher_idx, std::uint16_t pos) const
{
    return switchers[switcher_idx].isSwitched(pos);
}

//------------------------------------------------------------------------------
//
//------------------------------------------------------------------------------
float CHS2tSwitchers::getKeyInsertSoundSignal(size_t idx) const
{
    return is_key.getSoundSignal(idx);
}

//------------------------------------------------------------------------------
//
//------------------------------------------------------------------------------
float CHS2tSwitchers::getKeyTurnSoundSignal(size_t idx) const
{
    return key_state.getSoundSignal(idx);
}

//------------------------------------------------------------------------------
//
//------------------------------------------------------------------------------
float CHS2tSwitchers::getSoundSignal(size_t switcher_idx) const
{
    return switchers[switcher_idx].getSoundSignal();
}

//------------------------------------------------------------------------------
//
//------------------------------------------------------------------------------
void CHS2tSwitchers::ode_system(const state_vector_t &Y,
                                   state_vector_t &dYdt,
                                   double t)
{
    (void) Y;
    (void) dYdt;
    (void) t;
}

//------------------------------------------------------------------------------
//
//------------------------------------------------------------------------------
void CHS2tSwitchers::step(double t, double dt)
{
    // Управление ключом панели из IOController
    if (iocontrols)
    {
        // Поворот ключа
        if (iocontrols->contains(iocontrol_cab, panel_key_turn_id))
        {
            setKeyOn(iocontrols->getBool(iocontrol_cab, panel_key_turn_id));
        }

        // Снятие/установка ключа
        if (iocontrols->contains(iocontrol_cab, panel_key_presence_id))
        {
            insertKey(iocontrols->getBool(iocontrol_cab, panel_key_presence_id));
        }
    }

    // Применение позиций тумблеров из IOController;
    // возвращает true, если позиция назначена из сигнала
    auto applyIO = [this](std::size_t idx) -> bool
    {
        if (iocontrols && iocontrols->contains(iocontrol_cab, switcher_io_ids[idx]))
        {
            double v = iocontrols->getValue(iocontrol_cab, switcher_io_ids[idx]);
            switchers[idx].setPosition(static_cast<std::uint16_t>(std::lround(v)));
            return true;
        }

        return false;
    };

    for (const auto& idx : locked_idx)
    {
        if (isKeyOn())
        {
            // При разблокированной панели управляем переключателями
            applyIO(idx);
        }
        else
        {
            // При заблокированной панели переключатели в нулевой позиции
            switchers[idx].setPosition(default_pos[idx]);
        }
    }

    for (const auto& idx : no_locked_idx)
    {
        // Управляем переключателями
        applyIO(idx);
    }
}

//------------------------------------------------------------------------------
//
//------------------------------------------------------------------------------
void CHS2tSwitchers::init()
{
    switchers[EPB].setNumPositions(EPB_NUM);
    switchers[EPB].setInitPosition(default_pos[EPB]);

    switchers[COMPR_1].setNumPositions(COMPR_NUM);
    switchers[COMPR_1].setInitPosition(default_pos[COMPR_1]);

    switchers[PANT_FWD].setNumPositions(PANT_NUM);
    switchers[PANT_FWD].setInitPosition(default_pos[PANT_FWD]);

    switchers[FAST_SW].setNumPositions(FAST_SW_NUM);
    switchers[FAST_SW].setInitPosition(default_pos[FAST_SW]);

    switchers[FANS].setNumPositions(FANS_NUM);
    switchers[FANS].setInitPosition(default_pos[FANS]);

    switchers[COMPR_2].setNumPositions(COMPR_NUM);
    switchers[COMPR_2].setInitPosition(default_pos[COMPR_2]);

    switchers[PANT_BWD].setNumPositions(PANT_NUM);
    switchers[PANT_BWD].setInitPosition(default_pos[PANT_BWD]);

    switchers[BLINDS].setNumPositions(BLINDS_NUM);
    switchers[BLINDS].setInitPosition(default_pos[BLINDS]);

    switchers[CAB_LIGHT].setNumPositions(CAB_LIGHT_NUM);
    switchers[CAB_LIGHT].setInitPosition(default_pos[CAB_LIGHT]);

    switchers[BUFLIGHT_L].setNumPositions(BUFLIGHT_NUM);
    switchers[BUFLIGHT_L].setInitPosition(default_pos[BUFLIGHT_L]);

    switchers[BUFLIGHT_R].setNumPositions(BUFLIGHT_NUM);
    switchers[BUFLIGHT_R].setInitPosition(default_pos[BUFLIGHT_R]);

    switchers[SPOTLIGHT].setNumPositions(SPOTLIGHT_NUM);
    switchers[SPOTLIGHT].setInitPosition(default_pos[SPOTLIGHT]);

    switchers[EDT].setNumPositions(EDT_NUM);
    switchers[EDT].setInitPosition(default_pos[EDT]);
}

//------------------------------------------------------------------------------
//
//------------------------------------------------------------------------------
bool CHS2tSwitchers::isSwitchersOff() const
{
    for (const auto& idx : locked_idx)
    {
        if (switchers[idx].getPosition() != default_pos[idx])
        {
            return false;
        }
    }

    return true;
}
