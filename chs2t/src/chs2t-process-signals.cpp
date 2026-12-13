#include    "chs2t.h"

#include    "alsn-ukbm.h"
#include    "blinds.h"
#include    "generator.h"
#include    "handle-edt.h"
#include    "motor.h"
#include    "chs2t-signals.h"
#include    "sl2m.h"
#include    "stepswitch.h"

#include    <automatic-train-stop.h>
#include    <brake-crane.h>
#include    <brake-mech.h>
#include    <coupling.h>
#include    <coupling-operating-rod.h>
#include    <epb-2line-control.h>
#include    <epb-converter.h>
#include    <loco-crane.h>
#include    <motor-compressor-dc.h>
#include    <motor-fan-dc.h>
#include    <pantograph.h>
#include    <pneumo-anglecock.h>
#include    <pneumo-combine-crane.h>
#include    <pneumo-hose-epb.h>
#include    <pneumo-shutoff-valve.h>
#include    <protective-device.h>
#include    <reservoir.h>
#include    <sanding-system.h>
#include    <train-horn.h>

//------------------------------------------------------------------------------
//
//------------------------------------------------------------------------------
void CHS2T::signalsOutput(const simulator_time_t& t, const double& dt)
{
    (void) t;
    (void) dt;

    analogSignal[SERIAL_NUMBER] = 1543.0f;

    // Вращение колёсных пар
    analogSignal[WHEELSET_1] = static_cast<float>(wheel_rotation_angle[0] / 2.0 / Physics::PI);
    analogSignal[WHEELSET_2] = static_cast<float>(wheel_rotation_angle[1] / 2.0 / Physics::PI);
    analogSignal[WHEELSET_3] = static_cast<float>(wheel_rotation_angle[2] / 2.0 / Physics::PI);
    analogSignal[WHEELSET_4] = static_cast<float>(wheel_rotation_angle[3] / 2.0 / Physics::PI);
    analogSignal[WHEELSET_5] = static_cast<float>(wheel_rotation_angle[4] / 2.0 / Physics::PI);
    analogSignal[WHEELSET_6] = static_cast<float>(wheel_rotation_angle[5] / 2.0 / Physics::PI);

    // Открытие жалюзи охлаждения пуско-тормозных резисторов
    analogSignal[BLINDS] = blinds->getPosition();

    // Состояние токоприемников
    analogSignal[PANT1_POS] = static_cast<float>(pantographs[PANT1]->getHeight());
    analogSignal[PANT2_POS] = static_cast<float>(pantographs[PANT2]->getHeight());

    // Поворот часовой и минутной стрелки на скоростемерах
    analogSignal[TIME_3SL2M_HOUR] = static_cast<float>(t.time.hour()) + static_cast<float>(t.time.minute()) / 60.0f;
    analogSignal[TIME_3SL2M_MINUTE] = static_cast<float>(t.time.minute()) + static_cast<float>(t.time.sec()) / 60.0f;

    // Кабины
    for (auto cab_idx : {CAB1, CAB2})
    {
        std::uint16_t d = (SPOTLIGHT_BWD - SPOTLIGHT_FWD) * cab_idx;

        // Прожектор
        const bool s_low = sw_panel[cab_idx].isSwitched(CHS2tSwitchers::SPOTLIGHT, CHS2tSwitchers::SPOTLIGHT_LOW);
        const bool s_high = sw_panel[cab_idx].isSwitched(CHS2tSwitchers::SPOTLIGHT, CHS2tSwitchers::SPOTLIGHT_HIGH);
        analogSignal[SPOTLIGHT_FWD + d] = 0.5f * static_cast<float>(s_low) + static_cast<float>(s_high);

        // Буферные огни
        const bool l_w = sw_panel[cab_idx].isSwitched(CHS2tSwitchers::BUFLIGHT_L, CHS2tSwitchers::BUFLIGHT_WHITE);
        const bool l_r = sw_panel[cab_idx].isSwitched(CHS2tSwitchers::BUFLIGHT_L, CHS2tSwitchers::BUFLIGHT_RED);
        const bool r_w = sw_panel[cab_idx].isSwitched(CHS2tSwitchers::BUFLIGHT_R, CHS2tSwitchers::BUFLIGHT_WHITE);
        const bool r_r = sw_panel[cab_idx].isSwitched(CHS2tSwitchers::BUFLIGHT_R, CHS2tSwitchers::BUFLIGHT_RED);
        analogSignal[BUFFERLIGHT_FWD_L_WHITE + d] = static_cast<float>(l_w);
        analogSignal[BUFFERLIGHT_FWD_L_RED + d] = static_cast<float>(l_r);
        analogSignal[BUFFERLIGHT_FWD_R_WHITE + d] = static_cast<float>(r_w);
        analogSignal[BUFFERLIGHT_FWD_R_RED + d] = static_cast<float>(r_r);

        // Свет в кабине
        const bool k_low = sw_panel[cab_idx].isSwitched(CHS2tSwitchers::CAB_LIGHT, CHS2tSwitchers::CAB_LIGHT_LOW);
        const bool k_high = sw_panel[cab_idx].isSwitched(CHS2tSwitchers::CAB_LIGHT, CHS2tSwitchers::CAB_LIGHT_HIGH);
        analogSignal[CAB1_LIGHT_CABINE + d] = 0.5f * static_cast<float>(k_low) + static_cast<float>(k_high);

        // Подсветка приборов
        const bool d_low = sw_panel[cab_idx].isSwitched(CHS2tSwitchers::CAB_LIGHT, CHS2tSwitchers::CAB_LIGHT_DEVICES_LOW);
        const bool d_high = sw_panel[cab_idx].isSwitched(CHS2tSwitchers::CAB_LIGHT, CHS2tSwitchers::CAB_LIGHT_DEVICES_HIGH);
        analogSignal[CAB1_LIGHT_DEVICES + d] = 0.5f * static_cast<float>(d_low) + static_cast<float>(d_high);

        // Лампы локомотивного светофора
        analogSignal[CAB1_LS_WHITE + d] = safety_device[cab_idx]->getWhiteLamp();
        analogSignal[CAB1_LS_RED + d] = safety_device[cab_idx]->getRedLamp();
        analogSignal[CAB1_LS_REDYELLOW + d] = safety_device[cab_idx]->getRedYellowLamp();
        analogSignal[CAB1_LS_YELLOW + d] = safety_device[cab_idx]->getYellowLamp();
        analogSignal[CAB1_LS_GREEN + d] = safety_device[cab_idx]->getGreenLamp();

        // Сигнальные лампы
        analogSignal[CAB1_SIGLIGHT_SHUTOFF_PANTS + d] = static_cast<float>( !pant_switch[PANT1].getState() && !pant_switch[PANT2].getState() );

        analogSignal[CAB1_SIGLIGHT_BATTERY1 + d] = 0.0f;
        analogSignal[CAB1_SIGLIGHT_BATTERY2 + d] = 0.0f;
        analogSignal[CAB1_SIGLIGHT_RESISTS_FAN + d] = static_cast<float>(motor_fan_ptr->isPowered());
        analogSignal[CAB1_SIGLIGHT_BLINDS + d] = static_cast<float>(blinds->isOpened());
        analogSignal[CAB1_SIGLIGHT_ZASHITA + d] = 0.0f;
        analogSignal[CAB1_SIGLIGHT_PESOK + d] = static_cast<float>(sand_system->isSandDelivery());
        analogSignal[CAB1_SIGLIGHT_NO_BRAKES_RELEASE + d] = static_cast<float>(brake_mech[cab_idx]->getBCpressure() > 0.05);
        analogSignal[CAB1_SIGLIGHT_SYNC_FAIL + d] = 0.0f;
        analogSignal[CAB1_SIGLIGHT_0 + d] = static_cast<float>(stepSwitch->isZero());
        analogSignal[CAB1_SIGLIGHT_S + d] = static_cast<float>(stepSwitch->isSeries());
        analogSignal[CAB1_SIGLIGHT_SP + d] = static_cast<float>(stepSwitch->isSeriesParallel());
        analogSignal[CAB1_SIGLIGHT_P + d] = static_cast<float>(stepSwitch->isParallel());
        analogSignal[CAB1_SIGLIGHT_REOSTAT + d] = static_cast<float>(EDT);
        analogSignal[CAB1_SIGLIGHT_EPB_BRAKE + d] = static_cast<float>(epb_control->stateBrakeLamp());
        analogSignal[CAB1_SIGLIGHT_EPB_HOLD + d] = static_cast<float>(epb_control->stateHoldLamp());
        analogSignal[CAB1_SIGLIGHT_EPB_CONTROL + d] = static_cast<float>(epb_control->stateReleaseLamp());

        analogSignal[CAB1_SIGLIGHT_COMPR_1 + d] = static_cast<float>(motor_compressor[MK1]->isPowered());
        analogSignal[CAB1_SIGLIGHT_COMPR_2 + d] = static_cast<float>(motor_compressor[MK2]->isPowered());

        // Циферблаты
        analogSignal[CAB1_BATTERY_VOLTAGE + d] = static_cast<float>(U_bat / 100.0);
        analogSignal[CAB1_EPB_VOLTAGE + d] = static_cast<float>(epb_converter->getOutputVoltage() / 100.0);
        analogSignal[CAB1_WIRE_VOLTAGE + d] = static_cast<float>(U_kr / 4000.0);

        analogSignal[CAB1_KONTROLLER_POSITION + d] = static_cast<float>(stepSwitch->getPoz()) / 42.0f;

        if (EDT)
        {
            analogSignal[CAB1_ENGINE_CURRENT_1_2 + d] = 0.0f;
            analogSignal[CAB1_ENGINE_CURRENT_3_4 + d] = static_cast<float>(abs(generator->getIf()) / 1000.0);
            analogSignal[CAB1_ENGINE_CURRENT_5_6 + d] = static_cast<float>(abs(generator->getIa()) / 1000.0);
        }
        else
        {
            analogSignal[CAB1_ENGINE_CURRENT_1_2 + d] = static_cast<float>(motor->getI12() / 1000.0);
            analogSignal[CAB1_ENGINE_CURRENT_3_4 + d] = static_cast<float>(motor->getI34() / 1000.0);
            analogSignal[CAB1_ENGINE_CURRENT_5_6 + d] = static_cast<float>(motor->getI56() / 1000.0);
        }

        analogSignal[CAB1_PRESSURE_BP + d] = static_cast<float>(brakepipe->getPressure() / 1.0);
        analogSignal[CAB1_PRESSURE_ER + d] = static_cast<float>(brake_crane[cab_idx]->getERpressure() / 1.0);
        analogSignal[CAB1_PRESSURE_REF + d] = static_cast<float>(brake_ref_res->getPressure() / 1.0);
        analogSignal[CAB1_PRESSURE_FL + d] = static_cast<float>(main_reservoir->getPressure() / 1.6);
        analogSignal[CAB1_PRESSURE_BC + d] = static_cast<float>(brake_mech[cab_idx]->getBCpressure() / 1.0);

        // Контроллер машиниста
        analogSignal[CAB1_KM_IS_REVERS_HANDLE + d] = static_cast<float>(km21KR2[cab_idx].isReversHandle());
        analogSignal[CAB1_KM_REVERSOR_POS + d] = static_cast<float>(stepSwitch->getReverseState());
        analogSignal[CAB1_KM_CONTROLLER_POS + d] = static_cast<float>(km21KR2[cab_idx].getMainPos());
        analogSignal[CAB1_KM_CONTROLLER_HEIGHT + d] = static_cast<float>(km21KR2[cab_idx].getMainHeight());
        analogSignal[CAB1_BRAKE_STICK_POS + d] = handleEDT[cab_idx]->getHandlePos();

        // Приборы управления тормозами
        analogSignal[CAB1_SHUTOFF_CRANE_POS + d] = static_cast<float>(shutoff_crane[cab_idx]->getHandlePosition());
        analogSignal[CAB1_COMBINE_CRANE_POS + d] = static_cast<float>(combine_crane[cab_idx]->getCombineCraneHandlePosition());
        analogSignal[CAB1_BRAKE_CRANE_HANDLE_POS + d] = static_cast<float>(brake_crane[cab_idx]->getHandlePosition());
        analogSignal[CAB1_LOCO_CRANE_HANDLE_POS + d] = static_cast<float>(loco_crane[cab_idx]->getHandlePosition());
        analogSignal[CAB1_AUTOSTOP_IS_KEY + d] = static_cast<float>(epk[cab_idx]->isKey());
        analogSignal[CAB1_AUTOSTOP_KEY_POS + d] = static_cast<float>(epk[cab_idx]->isKeyOn());

        // Педали
        analogSignal[CAB1_SAND + d] = static_cast<float>(sand_system->isSandDelivery());
        analogSignal[CAB1_TIFON + d] = static_cast<float>(horn[cab_idx]->isTifon());

        // Кнопки
        analogSignal[CAB1_WHISTLE + d] = static_cast<float>(horn[cab_idx]->isSvistok());
        analogSignal[CAB1_BRAKE_RELEASE + d] = static_cast<float>(button_loco_release[cab_idx].getState());
        analogSignal[CAB1_RESET_POS_TO_NONREOSTAT + d] = static_cast<float>(button_sbros_cpc[cab_idx].getState());
        analogSignal[CAB1_FAST_SWITCH_OFF + d] = 0.0f;
        analogSignal[CAB1_RBS + d] = static_cast<float>(rb[cab_idx][RBS].getState());
        analogSignal[CAB1_RB_1 + d] = static_cast<float>(rb[cab_idx][RB1].getState());
        analogSignal[CAB1_RBP + d] = static_cast<float>(rb[cab_idx][RBP].getState());
        analogSignal[CAB1_P_SAND + d] = 0.0f;
        analogSignal[CAB1_P_TIFON + d] = 0.0f;
        analogSignal[CAB1_P_WHISTLE + d] = 0.0f;
        analogSignal[CAB1_MANEOURUS_POS_INC + d] = 0.0f;
        analogSignal[CAB1_MANEOURUS_POS_RESET + d] = 0.0f;
        analogSignal[CAB1_MANEOURUS_WHISTLE + d] = 0.0f;

        // Переключатели
        analogSignal[CAB1_SWITCHERS_PANEL_IS_KEY + d] = static_cast<float>(sw_panel[cab_idx].isKey());
        analogSignal[CAB1_SWITCHERS_PANEL_KEY_POS + d] = static_cast<float>(sw_panel[cab_idx].isKeyOn());
        // Верхний ряд
        analogSignal[CAB1_SWITCHER_EPB + d] = static_cast<float>(sw_panel[cab_idx].getSwitcherPosition(CHS2tSwitchers::EPB));
        analogSignal[CAB1_SWITCHER_COMPR_1 + d] = static_cast<float>(sw_panel[cab_idx].getSwitcherPosition(CHS2tSwitchers::COMPR_1));
        analogSignal[CAB1_SWITCHER_PANT_FWD + d] = static_cast<float>(sw_panel[cab_idx].getSwitcherPosition(CHS2tSwitchers::PANT_FWD));
        analogSignal[CAB1_SWITCHER_FAST_SWITCH + d] = static_cast<float>(sw_panel[cab_idx].getSwitcherPosition(CHS2tSwitchers::FAST_SW));
        // Средний ряд
        analogSignal[CAB1_SWITCHER_FANS + d] = static_cast<float>(sw_panel[cab_idx].getSwitcherPosition(CHS2tSwitchers::FANS));
        analogSignal[CAB1_SWITCHER_COMPR_2 + d] = static_cast<float>(sw_panel[cab_idx].getSwitcherPosition(CHS2tSwitchers::COMPR_2));
        analogSignal[CAB1_SWITCHER_PANT_BWD + d] = static_cast<float>(sw_panel[cab_idx].getSwitcherPosition(CHS2tSwitchers::PANT_BWD));
        analogSignal[CAB1_SWITCHER_AUXCOMPR_SAND_BLINDS + d] = static_cast<float>(sw_panel[cab_idx].getSwitcherPosition(CHS2tSwitchers::BLINDS));
        // Нижний ряд
        analogSignal[CAB1_SWITCHER_LIGHT_CAB_DEVICES + d] = static_cast<float>(sw_panel[cab_idx].getSwitcherPosition(CHS2tSwitchers::CAB_LIGHT));
        analogSignal[CAB1_SWITCHER_BUFFERLIGHT_L + d] = static_cast<float>(sw_panel[cab_idx].getSwitcherPosition(CHS2tSwitchers::BUFLIGHT_L));
        analogSignal[CAB1_SWITCHER_BUFFERLIGHT_R + d] = static_cast<float>(sw_panel[cab_idx].getSwitcherPosition(CHS2tSwitchers::BUFLIGHT_R));
        analogSignal[CAB1_SWITCHER_SPOTLIGHT + d] = static_cast<float>(sw_panel[cab_idx].getSwitcherPosition(CHS2tSwitchers::SPOTLIGHT));
        // Выключатель ЭДТ
        analogSignal[CAB1_SWITCHER_EDT + d] = static_cast<float>(sw_panel[cab_idx].getSwitcherPosition(CHS2tSwitchers::EDT));

        // Скоростемер
        analogSignal[CAB1_3SL2M_SPEED + d] = speed_meter[cab_idx]->getArrowPos();
        analogSignal[CAB1_3SL2M_SHAFT + d] = speed_meter[cab_idx]->getShaftPos();

        // Прочее
        analogSignal[CAB1_INDICATOR_FAST_SWITCH + d] = static_cast<float>(bv->getLampState());
        analogSignal[CAB1_DIMMER_LIGHT_DEVICES + d] = 1.0f;
        analogSignal[CAB1_POWER_TRAINHEAT_KEY + d] = 0.0f;
        analogSignal[CAB1_POWER_TRAINHEAT_INDICATOR + d] = 0.0f;
        analogSignal[CAB1_STOP_HANDLE + d] = 0.0f;
        analogSignal[CAB1_SIGLIGHT_RESERVOIR_CLEAR + d] = 0.0f;
    }

    // Углы переднего рукава питательной магистрали
    analogSignal[HOSE_FL_FWD_ANGLE_SIDE] = hose_fl_fwd->getSideAngle() + 1.0;
    analogSignal[HOSE_FL_FWD_ANGLE_DOWN] = hose_fl_fwd->getDownAngle() + 1.0;
    analogSignal[HOSE_FL_FWD_ANGLE_HEAD_UP] = hose_fl_fwd->getHeadUpAngle() + 1.0;
    // Рукоятка переднего концевого крана питательной магистрали
    analogSignal[ANGLECOCK_FL_FWD_STATE] = anglecock_fl_fwd->getHandlePosition();

    // Углы заднего рукава питательной магистрали
    analogSignal[HOSE_FL_BWD_ANGLE_SIDE] = hose_fl_bwd->getSideAngle() + 1.0;
    analogSignal[HOSE_FL_BWD_ANGLE_DOWN] = hose_fl_bwd->getDownAngle() + 1.0;
    analogSignal[HOSE_FL_BWD_ANGLE_HEAD_UP] = hose_fl_bwd->getHeadUpAngle() + 1.0;
    // Рукоятка заднего концевого крана питательной магистрали
    analogSignal[ANGLECOCK_FL_BWD_STATE] = anglecock_fl_bwd->getHandlePosition();


    // Углы переднего рукава тормозной магистрали
    analogSignal[HOSE_BP_FWD_ANGLE_SIDE] = hose_bp_fwd->getSideAngle() + 1.0;
    analogSignal[HOSE_BP_FWD_ANGLE_DOWN] = hose_bp_fwd->getDownAngle() + 1.0;
    analogSignal[HOSE_BP_FWD_ANGLE_HEAD_UP] = hose_bp_fwd->getHeadUpAngle() + 1.0;
    // Рукоятка переднего концевого крана тормозной магистрали
    analogSignal[ANGLECOCK_BP_FWD_STATE] = anglecock_bp_fwd->getHandlePosition();
    // Фиксация на кронштейне
    analogSignal[HOSE_BP_FWD_HOLDER_STATE] = static_cast<float>(hose_bp_fwd->isFixed());

    // Углы заднего рукава тормозной магистрали
    analogSignal[HOSE_BP_BWD_ANGLE_SIDE] = hose_bp_bwd->getSideAngle() + 1.0;
    analogSignal[HOSE_BP_BWD_ANGLE_DOWN] = hose_bp_bwd->getDownAngle() + 1.0;
    analogSignal[HOSE_BP_BWD_ANGLE_HEAD_UP] = hose_bp_bwd->getHeadUpAngle() + 1.0;
    // Рукоятка заднего концевого крана тормозной магистрали
    analogSignal[ANGLECOCK_BP_BWD_STATE] = anglecock_bp_bwd->getHandlePosition();
    // Фиксация на кронштейне
    analogSignal[HOSE_BP_BWD_HOLDER_STATE] = static_cast<float>(hose_bp_bwd->isFixed());


    // По-хорошему специфику автосцепки СА-3 (замок, замкодержатель) надо считать
    // в модуле sa3, но её не достать через абстрактный интерфейс Coupling
    // Не придумал как лучше сделать, посчитаем прямо здесь.

    // Передняя автосцепка
    // Замок и замкодержатель нормально выступают на ~4 см, и поворачиваются внутрь
    // от упора об соседнюю автосцепку, считаем упор по зазору из расчётов продольной динамики
    // (с учётом возможного зазора на ещё -1 см внутрь) и приводим к значениям 0.0f .. 1.0f
    float push;
    push = coupling_fwd->isLinked() ? std::clamp(0.04 - coupling_fwd->getCurrentDelta(), 0.0, 0.05) * 20.0f : 0.0f;
    // Анимация расцепного рычага, от 0.0f до 4.0f, см. описание в модуле рычага
    analogSignal[COUPLING_FWD_OPERATING_ROD] = oper_rod_fwd->getRodState();
    // Состояние замка автосцепки находим в управляющем сигнале к модулю соединения,
    // только со знаком минус, и учитываем поворот об соседнюю автосцепку до сцепления
    analogSignal[COUPLING_FWD_LOCK_STATE] = std::max(-static_cast<float>(coupling_fwd->getOutputSignal(COUPL_OUTPUT_REF_STATE)),
                                                     coupling_fwd->isCoupled() ? 0.0f : push);
    // Состояние замкодержателя
    analogSignal[COUPLING_FWD_LOCKKEEPER] = push;
    // Поворот автосцепки к соседней, 0.0f .. 2.0f, д.е. от максимального угла
    analogSignal[COUPLING_FWD_ROTATE_STATE] = coupling_fwd->getSideAngleState();
    // Смещение автосцепки к соседней, м
    analogSignal[COUPLING_FWD_SHIFT] = coupling_fwd->getShift();

    // Задняя автосцепка, аналогично передней
    push = coupling_bwd->isLinked() ? std::clamp(0.04 - coupling_bwd->getCurrentDelta(), 0.0, 0.05) * 20.0f : 0.0f;
    analogSignal[COUPLING_BWD_OPERATING_ROD] = oper_rod_bwd->getRodState();
    analogSignal[COUPLING_BWD_LOCK_STATE] = std::max(-static_cast<float>(coupling_bwd->getOutputSignal(COUPL_OUTPUT_REF_STATE)),
                                                     coupling_bwd->isCoupled() ? 0.0f : push);
    analogSignal[COUPLING_BWD_LOCKKEEPER] = push;
    analogSignal[COUPLING_BWD_ROTATE_STATE] = coupling_bwd->getSideAngleState();
    analogSignal[COUPLING_BWD_SHIFT] = coupling_bwd->getShift();
}
