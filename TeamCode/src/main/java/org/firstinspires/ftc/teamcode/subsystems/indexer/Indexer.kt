package org.firstinspires.ftc.teamcode.subsystems.indexer

import com.bylazar.telemetry.TelemetryManager
import com.qualcomm.robotcore.hardware.HardwareMap
import com.seattlesolvers.solverslib.command.SubsystemBase
import com.seattlesolvers.solverslib.util.MathUtils
import org.firstinspires.ftc.teamcode.constants.SubsystemConfigurableTargets
import org.firstinspires.ftc.teamcode.constants.SubsystemPresetTargets
import org.firstinspires.ftc.teamcode.utils.devices.OpMotorEx
import java.util.function.BooleanSupplier

class Indexer(private val hardwareMap: HardwareMap): SubsystemBase() {

    private lateinit var indexerMotor: OpMotorEx

    private var indexerTargetVelocity: Double = 0.0

    private var configurableIndexerVelocity: Double = 0.0

    init {
        // Initialization code
        configureIndexer()
    }

    /** Runs every cycle */
    override fun periodic() {
        if (configurableIndexerVelocity.equals(SubsystemConfigurableTargets.INDEXER_CONFIGURABLE_RPM).not()) {
            updateIndexerConfigurableVelocity(SubsystemConfigurableTargets.INDEXER_CONFIGURABLE_RPM)
        }
    }

    /**
     * Updates [configurableIndexerVelocity] with the value of [SubsystemConfigurableTargets.INDEXER_CONFIGURABLE_RPM]
     */
    private fun updateIndexerConfigurableVelocity(newIndexerVelocityPower: Double) {
        configurableIndexerVelocity = newIndexerVelocityPower
    }

    /**
     * Enables the rollers with the [SubsystemPresetTargets.INDEXER_PRESET_SHOOTING_POWER] value.
     * @return a [Runnable] which enables the rollers at the given velocity.
     */
    fun enableIndexerShootingVelocity(): Runnable {
        return {
            indexerTargetVelocity = SubsystemPresetTargets.INDEXER_PRESET_SHOOTING_POWER

            indexerMotor.setPower(SubsystemPresetTargets.INDEXER_PRESET_SHOOTING_POWER)
        }
    }

    /**
     * Enables the rollers with the [SubsystemPresetTargets.INDEXER_PRESET_IDLE_POWER] value.
     * @return a [Runnable] which enables the rollers with the given velocity.
     */
    fun enableIndexerIdleVelocity(): Runnable {
        return {
            indexerTargetVelocity = SubsystemPresetTargets.INDEXER_PRESET_IDLE_POWER

            indexerMotor.setPower(SubsystemPresetTargets.INDEXER_PRESET_IDLE_POWER)
        }
    }

    /**
     * Enables the rollers with the [SubsystemPresetTargets.INDEXER_PRESET_IDLE_POWER] value.
     * @return a [Runnable] which enables the rollers with the given velocity.
     */
    fun enableIndexerReversedVelocity(): Runnable {
        return {
            indexerTargetVelocity = SubsystemPresetTargets.INDEXER_REVERSED_POWER

            indexerMotor.setPower(SubsystemPresetTargets.INDEXER_REVERSED_POWER)
        }
    }

    /**
     * Enables the rollers with the [SubsystemConfigurableTargets.INDEXER_CONFIGURABLE_RPM] value.
     * @return a [Runnable] which enables the rollers with the given velocity.
     */
    fun enableIndexerConfigurableVelocity(): Runnable {
        return {
            val clampedVelocityRPM = MathUtils.clamp(configurableIndexerVelocity,0.0, 1.0)
            indexerTargetVelocity = clampedVelocityRPM

            indexerMotor.setPower(indexerTargetVelocity)
        }
    }

    /**
     * Creates an [com.seattlesolvers.solverslib.command.InstantCommand] based off the [OpMotorEx.stopMotor] method.
     */
    fun stopIndexer(): Runnable {
        return Runnable {
            indexerTargetVelocity = 0.0
            indexerMotor.stopMotor()
            indexerMotor.stopMotor()
        }
    }

    /**
     * @return whether the indexer has reached its [indexerTargetVelocity]
     */
    fun getIsAtTarget(): Boolean {
        return true
    }

    fun getIndexerFull(): BooleanSupplier {
        return { IndexerConstants.Control.INDEX_POLLEN_CURRENT_THRESHOLD.amps < indexerMotor.getCurrent().asDouble }
    }

    // Valuable indexer information, call inside Robot.printTelelmetry()
    fun log(telemetry: TelemetryManager) {
        telemetry.addLine("Indexer")
        telemetry.addData("Indexer Velocity RPM", indexerMotor.getVelocity().get().rpm)
        telemetry.addData("Indexer Target Velocity Power", indexerTargetVelocity)
        telemetry.addData("At target", getIsAtTarget())
        telemetry.addData("Motor Current", indexerMotor.getCurrent().asDouble)
    }

    private fun configureIndexer() {
        indexerMotor = OpMotorEx(hardwareMap, IndexerConstants.Identification.INDEXER_MOTOR_ID)
        indexerMotor.applyConfigurationAndResetEncoder(IndexerConstants.Configuration.indexerConfiguration)
    }
}