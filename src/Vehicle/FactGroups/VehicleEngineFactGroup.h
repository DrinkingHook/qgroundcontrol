#pragma once

#include "FactGroup.h"

class VehicleEngineFactGroup : public FactGroup
{
    Q_OBJECT
    Q_PROPERTY(Fact *oilPressure      READ oilPressure      CONSTANT)
    Q_PROPERTY(Fact *lubePressure     READ lubePressure     CONSTANT)
    Q_PROPERTY(Fact *fuelQuantity     READ fuelQuantity     CONSTANT)
    Q_PROPERTY(Fact *coolantTemp      READ coolantTemp      CONSTANT)
    Q_PROPERTY(Fact *oilTemp          READ oilTemp          CONSTANT)
    Q_PROPERTY(Fact *turboPressure    READ turboPressure    CONSTANT)
    Q_PROPERTY(Fact *egt0             READ egt0             CONSTANT)
    Q_PROPERTY(Fact *egt1             READ egt1             CONSTANT)
    Q_PROPERTY(Fact *egt2             READ egt2             CONSTANT)
    Q_PROPERTY(Fact *egt3             READ egt3             CONSTANT)
    Q_PROPERTY(Fact *lambda           READ lambda           CONSTANT)
    Q_PROPERTY(Fact *gearboxOilTemp   READ gearboxOilTemp   CONSTANT)

public:
    explicit VehicleEngineFactGroup(QObject *parent = nullptr);

    Fact *oilPressure()    { return &_oilPressureFact; }
    Fact *lubePressure()   { return &_lubePressureFact; }
    Fact *fuelQuantity()   { return &_fuelQuantityFact; }
    Fact *coolantTemp()    { return &_coolantTempFact; }
    Fact *oilTemp()        { return &_oilTempFact; }
    Fact *turboPressure()  { return &_turboPressureFact; }
    Fact *egt0()           { return &_egt0Fact; }
    Fact *egt1()           { return &_egt1Fact; }
    Fact *egt2()           { return &_egt2Fact; }
    Fact *egt3()           { return &_egt3Fact; }
    Fact *lambda()         { return &_lambdaFact; }
    Fact *gearboxOilTemp() { return &_gearboxOilTempFact; }

    // Overrides from FactGroup
    void handleMessage(Vehicle *vehicle, const mavlink_message_t &message) final;

private:
    void _handleENGINEStatus(const mavlink_message_t &message);
    Fact _oilPressureFact    = Fact(0, QStringLiteral("oil_pressure"),    FactMetaData::valueTypeUint16);
    Fact _lubePressureFact   = Fact(0, QStringLiteral("lube_pressure"),   FactMetaData::valueTypeUint16);
    Fact _fuelQuantityFact   = Fact(0, QStringLiteral("fuel_quantity"),   FactMetaData::valueTypeUint16);
    Fact _coolantTempFact    = Fact(0, QStringLiteral("coolant_temp"),    FactMetaData::valueTypeUint16);
    Fact _oilTempFact        = Fact(0, QStringLiteral("oil_temp"),        FactMetaData::valueTypeUint16);
    Fact _turboPressureFact  = Fact(0, QStringLiteral("turbo_pressure"),  FactMetaData::valueTypeUint16);
    Fact _egt0Fact           = Fact(0, QStringLiteral("egt0"),            FactMetaData::valueTypeUint16);
    Fact _egt1Fact           = Fact(0, QStringLiteral("egt1"),            FactMetaData::valueTypeUint16);
    Fact _egt2Fact           = Fact(0, QStringLiteral("egt2"),            FactMetaData::valueTypeUint16);
    Fact _egt3Fact           = Fact(0, QStringLiteral("egt3"),            FactMetaData::valueTypeUint16);
    Fact _lambdaFact         = Fact(0, QStringLiteral("lambda"),          FactMetaData::valueTypeFloat);
    Fact _gearboxOilTempFact = Fact(0, QStringLiteral("gearbox_oil_temp"),FactMetaData::valueTypeUint16);
};
