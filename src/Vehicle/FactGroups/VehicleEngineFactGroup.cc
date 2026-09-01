#include "VehicleEngineFactGroup.h"
#include "Vehicle.h"

VehicleEngineFactGroup::VehicleEngineFactGroup(QObject *parent)
    : FactGroup(1000, QStringLiteral(":/json/Vehicle/EngineFact.json"), parent)
{
    _addFact(&_oilPressureFact);
    _addFact(&_lubePressureFact);
    _addFact(&_fuelQuantityFact);
    _addFact(&_coolantTempFact);
    _addFact(&_oilTempFact);
    _addFact(&_turboPressureFact);
    _addFact(&_egt0Fact);
    _addFact(&_egt1Fact);
    _addFact(&_egt2Fact);
    _addFact(&_egt3Fact);
    _addFact(&_lambdaFact);
    _addFact(&_gearboxOilTempFact);

    _oilPressureFact.setRawValue(qQNaN());
    _lubePressureFact.setRawValue(qQNaN());
    _fuelQuantityFact.setRawValue(qQNaN());
    _coolantTempFact.setRawValue(qQNaN());
    _oilTempFact.setRawValue(qQNaN());
    _turboPressureFact.setRawValue(qQNaN());
    _egt0Fact.setRawValue(qQNaN());
    _egt1Fact.setRawValue(qQNaN());
    _egt2Fact.setRawValue(qQNaN());
    _egt3Fact.setRawValue(qQNaN());
    _lambdaFact.setRawValue(qQNaN());
    _gearboxOilTempFact.setRawValue(qQNaN());
}

void VehicleEngineFactGroup::handleMessage(Vehicle *vehicle, const mavlink_message_t &message)
{
    Q_UNUSED(vehicle);

    switch (message.msgid) {
    case MAVLINK_MSG_ID_ENGINE_STATUS:
        _handleENGINEStatus(message);
        break;
    default:
        break;
    }
}

void VehicleEngineFactGroup::_handleENGINEStatus(const mavlink_message_t &message)
{
    mavlink_engine_status_t engine{};
    mavlink_msg_engine_status_decode(&message, &engine);

    _oilPressureFact.setRawValue(engine.oil_pressure);
    _lubePressureFact.setRawValue(engine.lube_pressure);
    _fuelQuantityFact.setRawValue(engine.fuel_quantity);
    _coolantTempFact.setRawValue(engine.coolant_temp);
    _oilTempFact.setRawValue(engine.oil_temp);
    _turboPressureFact.setRawValue(engine.turbo_pressure);
    _egt0Fact.setRawValue(engine. egt[0]);
    _egt1Fact.setRawValue(engine.egt[1]);
    _egt2Fact.setRawValue(engine.egt[2]);
    _egt3Fact.setRawValue(engine.egt[3]);
    _lambdaFact.setRawValue(engine.lambda);
    _gearboxOilTempFact.setRawValue(engine.gearbox_oil_temp);


    _setTelemetryAvailable(true);
}
