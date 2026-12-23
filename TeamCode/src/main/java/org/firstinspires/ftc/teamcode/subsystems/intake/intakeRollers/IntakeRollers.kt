package org.firstinspires.ftc.teamcode.subsystems.intake.intakeRollers

import com.bylazar.telemetry.TelemetryManager
import com.qualcomm.robotcore.hardware.HardwareMap
import com.seattlesolvers.solverslib.command.SubsystemBase
import com.seattlesolvers.solverslib.util.MathUtils
import org.firstinspires.ftc.teamcode.constants.SubsystemConfigurableTargets
import org.firstinspires.ftc.teamcode.constants.SubsystemPresetTargets
import org.firstinspires.ftc.teamcode.utils.devices.OpMotorEx
import java.util.function.BooleanSupplier

class IntakeRollers(private val hardwareMap: HardwareMap): SubsystemBase() {

    private lateinit var intakeRollersMotor: OpMotorEx

    private var intakeRollersTargetVelocity: Double = 0.0

    private var configurableIntakeRollersVelocity: Double = 0.0
    
    init {
        // Initialization code
        configureMotors()
    }

    /** Runs every cycle */
    override fun periodic() {
//        if (configurableIntakeRollersVelocity.rpm.equals(SubsystemConfigurableTargets.INTAKE_ROLLERS_CONFIGURABLE_RPM).not()) {
//            updateIntakeRollersConfigurableVelocity(SubsystemConfigurableTargets.INTAKE_ROLLERS_CONFIGURABLE_RPM)
//        }
    }

    /** Updates [configurableIntakeRollersVelocity] with the value of [SubsystemConfigurableTargets.INTAKE_ROLLERS_CONFIGURABLE_RPM] */
    private fun updateIntakeRollersConfigurableVelocity(newIntakeRollersVelocityPower: Double) {
        configurableIntakeRollersVelocity = newIntakeRollersVelocityPower
    }

    /**
     * Enables the rollers with the [SubsystemPresetTargets.INTAKE_ROLLERS_PRESET_POWER] value.
     * @return a [Runnable] which enables the rollers at the given velocity.
     */
    fun enableIntakeRollersPresetVelocity(): Runnable {
        return {
            intakeRollersTargetVelocity = SubsystemPresetTargets.INTAKE_ROLLERS_PRESET_POWER

            intakeRollersMotor.setPower(SubsystemPresetTargets.INTAKE_ROLLERS_PRESET_POWER)
        }
    }

    /**
     * Enables the rollers with the [SubsystemPresetTargets.INTAKE_ROLLERS_REVERSED_POWER] value.
     * @return a [Runnable] which enables the rollers at the given velocity.
     */
    fun enableIntakeRollersReversedVelocity(): Runnable {
        return {
            intakeRollersTargetVelocity = SubsystemPresetTargets.INTAKE_ROLLERS_REVERSED_POWER

            intakeRollersMotor.setPower(SubsystemPresetTargets.INTAKE_ROLLERS_REVERSED_POWER)
        }
    }

    /**
     * Enables the rollers with the [SubsystemConfigurableTargets.INTAKE_ROLLERS_CONFIGURABLE_RPM] value.
     * @return a [Runnable] which enables the rollers at the given velocity.
     */
    fun enableIntakeRollersConfigurableVelocity(): Runnable {
        return {
            val clampedVelocityRPM = MathUtils.clamp(configurableIntakeRollersVelocity, 0.0, 1.0)
            intakeRollersTargetVelocity = clampedVelocityRPM

            intakeRollersMotor.setPower(intakeRollersTargetVelocity)
        }
    }

    /**
     * Creates an [com.seattlesolvers.solverslib.command.InstantCommand] based off the [OpMotorEx.stopMotor] method.
     */
    fun stopIntakeRollers(): Runnable {
        return Runnable {
            intakeRollersTargetVelocity = 0.0
            intakeRollersMotor.stopMotor()
        }
    }

    /** @return whether the intake rollers have reached its target */
    fun getIsAtTarget(): Boolean {
        return true
    }

    fun getCurrentAboveThreshold(): BooleanSupplier {
        return { IntakeRollersConstants.Control.POLLEN_INTAKE_CURRENT_THRESHOLD.amps < intakeRollersMotor.getCurrent().asDouble }
    }

    // Logs useful values
    fun log(telemetry: TelemetryManager) {
        telemetry.addLine("Intake Rollers")
        telemetry.addData("Intake Rollers Velocity RPM", intakeRollersMotor.getVelocity().get().rpm)
        telemetry.addData("Intake Rollers Target Velocity Power", intakeRollersTargetVelocity)
        telemetry.addData("Lead Current", intakeRollersMotor.getCurrent().asDouble)
    }

    private fun configureMotors() {
        intakeRollersMotor = OpMotorEx(hardwareMap, IntakeRollersConstants.Identification.LEAD_INTAKE_ROLLERS_MOTOR_ID)
        intakeRollersMotor.applyConfigurationAndResetEncoder(IntakeRollersConstants.Configuration.leadMotorConfiguration)
    }
}