package minecrafttransportsimulator.entities.instances;

import java.util.HashMap;
import java.util.Iterator;
import java.util.Map;

import minecrafttransportsimulator.baseclasses.Point3D;
import minecrafttransportsimulator.jsondefs.JSONConfigSettings.ConfigGroundVehiclePhysics;
import minecrafttransportsimulator.mcinterface.InterfaceManager;
import minecrafttransportsimulator.sound.SoundInstance;
import minecrafttransportsimulator.systems.ConfigSystem;

final class GroundVehicleDynamics {
    private static final double GRAVITY = 9.81D;
    private static final double TICKS_PER_SECOND = 20D;
    private static final double DELTA_TIME = 1D / TICKS_PER_SECOND;
    private static final double MAX_YAW_ACCELERATION = 10D;
    private static final double MAX_YAW_RATE = 1.9D;
    private static final int DIAGNOSTIC_INTERVAL_TICKS = 20;
    private static final int DIAGNOSTIC_FIELDS_PER_WHEEL = 16;
    private static final int DIAGNOSTIC_X = 0;
    private static final int DIAGNOSTIC_Y = 1;
    private static final int DIAGNOSTIC_Z = 2;
    private static final int DIAGNOSTIC_NORMAL_LOAD = 3;
    private static final int DIAGNOSTIC_LONGITUDINAL_FORCE = 4;
    private static final int DIAGNOSTIC_LATERAL_FORCE = 5;
    private static final int DIAGNOSTIC_LONGITUDINAL_MU = 6;
    private static final int DIAGNOSTIC_LATERAL_MU = 7;
    private static final int DIAGNOSTIC_SLIP_ANGLE = 8;
    private static final int DIAGNOSTIC_LONGITUDINAL_USE = 9;
    private static final int DIAGNOSTIC_LATERAL_USE = 10;
    private static final int DIAGNOSTIC_COMBINED_USE = 11;
    private static final int DIAGNOSTIC_LATERAL_CAPACITY = 12;
    private static final int DIAGNOSTIC_SATURATED = 13;
    private static final int DIAGNOSTIC_WHEEL_SLIPPING = 14;
    private static final int DIAGNOSTIC_CONTACT = 15;
    static final int LOAD_FRONT_LEFT = 0;
    static final int LOAD_FRONT_RIGHT = 1;
    static final int LOAD_REAR_LEFT = 2;
    static final int LOAD_REAR_RIGHT = 3;
    static final int LOAD_STATIC_FRONT = 4;
    static final int LOAD_STATIC_REAR = 5;
    static final int LOAD_DYNAMIC_FRONT = 6;
    static final int LOAD_DYNAMIC_REAR = 7;
    static final int LOAD_LONGITUDINAL_TRANSFER = 8;
    static final int LOAD_LATERAL_FRONT_TRANSFER = 9;
    static final int LOAD_LATERAL_REAR_TRANSFER = 10;
    static final int LOAD_SUM = 11;
    static final int LOAD_CONTACT_COUNT = 12;
    static final int LOAD_RESULT_SIZE = 13;
    private final Map<PartGroundDevice, Double> previousLateralForces = new HashMap<>();
    private final Point3D localVelocity = new Point3D();
    private final Point3D worldForce = new Point3D();
    private final Point3D partCenter = new Point3D();
    private final MassAccumulator massAccumulator = new MassAccumulator();
    private final double[] normalLoadResult = new double[LOAD_RESULT_SIZE];
    private final double[] motiveFrictionByCorner = new double[4];
    private double[] diagnosticWheelData;
    private double[] diagnosticLateralFriction;
    private boolean[] diagnosticWheelContact;
    private PartGroundDevice[] diagnosticWheelParts;
    private String[] diagnosticLargestPartNames;
    private double[] diagnosticLargestPartMasses;
    private double[] diagnosticLargestPartX;
    private double[] diagnosticLargestPartY;
    private double[] diagnosticLargestPartZ;
    private double yawRate;
    private double brakeHoldSeconds;
    private long lastSkidSoundTick = Long.MIN_VALUE;
    private double previousLongitudinalSpeed;
    private double previousLateralSpeed;
    private double wheelbase;
    private double track;
    private double frontAxleZ;
    private double rearAxleZ;
    private double axleMidpointZ;
    private double centerOfMassX;
    private double centerOfMassY;
    private double centerOfMassZ;
    private double centerOfMassZForLoad;
    private double centerOfMassHeight;
    private double contactPlaneY;
    private boolean heightFromGeometry;
    private boolean hasPreviousVelocity;
    private long diagnosticCaptureTick = Long.MIN_VALUE;
    private long diagnosticSnapshotTick = Long.MIN_VALUE;
    private int diagnosticWheelCount;
    private boolean diagnosticWheelReferencesActive;
    private int diagnosticContactCount;
    private double diagnosticLongitudinalSpeed;
    private double diagnosticLateralSpeed;
    private double diagnosticYawRate;
    private double diagnosticYawDelta;
    private double diagnosticLateralForce;
    private double diagnosticYawMoment;
    private double diagnosticMass;
    private double diagnosticPartOwnMass;
    private double diagnosticPartMassScale;
    private double diagnosticResidualMass;
    private double diagnosticCenterOfMassX;
    private double diagnosticCenterOfMassY;
    private double diagnosticCenterOfMassZ;
    private double diagnosticCenterOfMassZForLoad;
    private double diagnosticFrontAxleX;
    private double diagnosticFrontAxleY;
    private double diagnosticFrontAxleCenterZ;
    private double diagnosticRearAxleX;
    private double diagnosticRearAxleY;
    private double diagnosticRearAxleCenterZ;
    private double diagnosticFrontAxleZ;
    private double diagnosticRearAxleZ;
    private double diagnosticWheelbase;
    private double diagnosticStaticFrontLoad;
    private double diagnosticStaticRearLoad;
    private double diagnosticDynamicFrontLoad;
    private double diagnosticDynamicRearLoad;
    private double diagnosticLongitudinalAcceleration;
    private double diagnosticLateralAcceleration;
    private double diagnosticLongitudinalTransfer;
    private double diagnosticFrontLateralTransfer;
    private double diagnosticRearLateralTransfer;
    private double diagnosticNormalLoadSum;
    private double diagnosticContactPlaneY;
    private double diagnosticCenterOfMassHeight;
    private int diagnosticPartCount;
    private int diagnosticNestedPartCount;
    private boolean diagnosticSlipping;
    private boolean diagnosticAirborne;
    private boolean diagnosticHeightFromGeometry;

    void reset() {
        previousLateralForces.clear();
        yawRate = 0D;
        brakeHoldSeconds = 0D;
        lastSkidSoundTick = Long.MIN_VALUE;
        previousLongitudinalSpeed = 0D;
        previousLateralSpeed = 0D;
        hasPreviousVelocity = false;
        diagnosticSnapshotTick = Long.MIN_VALUE;
        clearDiagnosticWheelReferences();
    }

    boolean shouldEmitDiagnostics(AEntityVehicleD_Moving vehicle) {
        return !vehicle.world.isClient() && ConfigSystem.settings.groundVehiclePhysics.diagnostics.value
                && vehicle.ticksExisted % DIAGNOSTIC_INTERVAL_TICKS == 0;
    }

    String getDiagnosticMessage(long tick) {
        if (diagnosticSnapshotTick != tick || diagnosticWheelData == null) {
            return null;
        }

        StringBuilder message = new StringBuilder(384);
        message.append("GVD state=").append(diagnosticAirborne ? "airborne" : "active");
        message.append(" vLong=").append(diagnosticLongitudinalSpeed).append("m/s");
        message.append(" vLat=").append(diagnosticLateralSpeed).append("m/s");
        message.append(" yawRate=").append(diagnosticYawRate).append("rad/s");
        message.append(" yawDelta=").append(diagnosticYawDelta).append("deg/tick");
        message.append(" sumLateral=").append(diagnosticLateralForce).append("N");
        message.append(" yawMoment=").append(diagnosticYawMoment).append("Nm");
        message.append(" contacts=").append(diagnosticContactCount);
        message.append(" slipping=").append(diagnosticSlipping);
        message.append(" mass=").append(diagnosticMass).append("kg");
        message.append(" partOwnMass=").append(diagnosticPartOwnMass).append("kg");
        message.append(" partMassScale=").append(diagnosticPartMassScale);
        message.append(" partResidual=").append(diagnosticResidualMass).append("kg@vehicleOriginApprox");
        message.append(" parts=").append(diagnosticPartCount).append(" nested=").append(diagnosticNestedPartCount);
        message.append(" COM=(").append(diagnosticCenterOfMassX).append(',')
                .append(diagnosticCenterOfMassY).append(',').append(diagnosticCenterOfMassZ).append(")blk");
        message.append(" COMzLoad=").append(diagnosticCenterOfMassZForLoad).append("blk");
        message.append(" COMtoAxles(rear/front)=")
                .append(diagnosticCenterOfMassZForLoad - diagnosticRearAxleZ).append('/')
                .append(diagnosticFrontAxleZ - diagnosticCenterOfMassZForLoad).append("blk");
        message.append(" axleF=(").append(diagnosticFrontAxleX).append(',').append(diagnosticFrontAxleY)
                .append(',').append(diagnosticFrontAxleCenterZ).append(") R=(")
                .append(diagnosticRearAxleX).append(',').append(diagnosticRearAxleY).append(',')
                .append(diagnosticRearAxleCenterZ).append(")blk");
        message.append(" axleStationsF/R=").append(diagnosticFrontAxleZ).append('/')
                .append(diagnosticRearAxleZ).append(" wheelbase=").append(diagnosticWheelbase)
                .append(" track=").append(track).append("blk");
        message.append(" COMheight=").append(diagnosticCenterOfMassHeight).append("blk contactY=")
                .append(diagnosticContactPlaneY).append(diagnosticHeightFromGeometry ? "(geometry)" : "(config)");
        message.append(" axleLoadStaticF/R=").append(diagnosticStaticFrontLoad).append('/')
                .append(diagnosticStaticRearLoad).append("N");
        message.append(" axleLoadDynamicF/R=").append(diagnosticDynamicFrontLoad).append('/')
                .append(diagnosticDynamicRearLoad).append("N");
        message.append(" aLong/aLat=").append(diagnosticLongitudinalAcceleration).append('/')
                .append(diagnosticLateralAcceleration).append("m/s2");
        message.append(" transferLong=").append(diagnosticLongitudinalTransfer)
                .append("N transferLatF/R=").append(diagnosticFrontLateralTransfer).append('/')
                .append(diagnosticRearLateralTransfer).append("N sumFz=").append(diagnosticNormalLoadSum).append("N");
        for (int partIndex = 0; partIndex < 3; ++partIndex) {
            if (diagnosticLargestPartNames[partIndex] != null) {
                message.append(" topPart").append(partIndex + 1).append('=')
                        .append(diagnosticLargestPartNames[partIndex]).append(':')
                        .append(diagnosticLargestPartMasses[partIndex] * diagnosticPartMassScale).append("kg@(")
                        .append(diagnosticLargestPartX[partIndex]).append(',')
                        .append(diagnosticLargestPartY[partIndex]).append(',')
                        .append(diagnosticLargestPartZ[partIndex]).append(")blk");
            }
        }
        for (int wheelIndex = 0; wheelIndex < diagnosticWheelCount; ++wheelIndex) {
            int offset = wheelIndex * DIAGNOSTIC_FIELDS_PER_WHEEL;
            double x = diagnosticWheelData[offset + DIAGNOSTIC_X];
            double z = diagnosticWheelData[offset + DIAGNOSTIC_Z];
            boolean front = z > 0D;
            message.append(" ").append(front ? "F" : "R")
                    .append(x > 0D ? "L" : "R").append("@(")
                    .append(diagnosticWheelData[offset + DIAGNOSTIC_X]).append(',')
                    .append(diagnosticWheelData[offset + DIAGNOSTIC_Y]).append(',')
                    .append(diagnosticWheelData[offset + DIAGNOSTIC_Z]).append(')');
            message.append("[contact=").append(diagnosticWheelData[offset + DIAGNOSTIC_CONTACT] > 0.5D);
            message.append(" Fz=").append(diagnosticWheelData[offset + DIAGNOSTIC_NORMAL_LOAD]);
            message.append(" Fx~=").append(diagnosticWheelData[offset + DIAGNOSTIC_LONGITUDINAL_FORCE]);
            message.append(" Fy=").append(diagnosticWheelData[offset + DIAGNOSTIC_LATERAL_FORCE]);
            message.append(" muX/muY=").append(diagnosticWheelData[offset + DIAGNOSTIC_LONGITUDINAL_MU]).append('/')
                    .append(diagnosticWheelData[offset + DIAGNOSTIC_LATERAL_MU]);
            message.append(" slip=").append(diagnosticWheelData[offset + DIAGNOSTIC_SLIP_ANGLE]).append("rad");
            message.append(" useX/Y/all=").append(diagnosticWheelData[offset + DIAGNOSTIC_LONGITUDINAL_USE]).append('/')
                    .append(diagnosticWheelData[offset + DIAGNOSTIC_LATERAL_USE]).append('/')
                    .append(diagnosticWheelData[offset + DIAGNOSTIC_COMBINED_USE]);
            message.append(" FyCap=").append(diagnosticWheelData[offset + DIAGNOSTIC_LATERAL_CAPACITY]);
            message.append(" saturated=").append(diagnosticWheelData[offset + DIAGNOSTIC_SATURATED] > 0.5D);
            message.append(" slipping=").append(diagnosticWheelData[offset + DIAGNOSTIC_WHEEL_SLIPPING] > 0.5D).append(']');
        }
        return message.toString();
    }

    private void beginDiagnosticCapture(AEntityVehicleD_Moving vehicle) {
        if (diagnosticWheelData == null) {
            diagnosticWheelData = new double[DIAGNOSTIC_FIELDS_PER_WHEEL * 4];
            diagnosticLateralFriction = new double[4];
            diagnosticWheelContact = new boolean[4];
            diagnosticWheelParts = new PartGroundDevice[4];
            diagnosticLargestPartNames = new String[3];
            diagnosticLargestPartMasses = new double[3];
            diagnosticLargestPartX = new double[3];
            diagnosticLargestPartY = new double[3];
            diagnosticLargestPartZ = new double[3];
        }
        clearDiagnosticWheelReferences();
        for (int index = 0; index < diagnosticWheelData.length; ++index) {
            diagnosticWheelData[index] = 0D;
        }
        for (int wheelIndex = 0; wheelIndex < diagnosticWheelContact.length; ++wheelIndex) {
            diagnosticLateralFriction[wheelIndex] = 0D;
            diagnosticWheelContact[wheelIndex] = false;
        }
        diagnosticCaptureTick = vehicle.ticksExisted;
        diagnosticSnapshotTick = Long.MIN_VALUE;
        diagnosticWheelCount = 0;
        diagnosticContactCount = 0;
        diagnosticLongitudinalSpeed = 0D;
        diagnosticLateralSpeed = 0D;
        diagnosticYawRate = 0D;
        diagnosticYawDelta = 0D;
        diagnosticLateralForce = 0D;
        diagnosticYawMoment = 0D;
        diagnosticMass = 0D;
        diagnosticPartOwnMass = 0D;
        diagnosticPartMassScale = 1D;
        diagnosticResidualMass = 0D;
        diagnosticCenterOfMassX = 0D;
        diagnosticCenterOfMassY = 0D;
        diagnosticCenterOfMassZ = 0D;
        diagnosticCenterOfMassZForLoad = 0D;
        diagnosticFrontAxleX = 0D;
        diagnosticFrontAxleY = 0D;
        diagnosticFrontAxleCenterZ = 0D;
        diagnosticRearAxleX = 0D;
        diagnosticRearAxleY = 0D;
        diagnosticRearAxleCenterZ = 0D;
        diagnosticFrontAxleZ = 0D;
        diagnosticRearAxleZ = 0D;
        diagnosticWheelbase = 0D;
        diagnosticStaticFrontLoad = 0D;
        diagnosticStaticRearLoad = 0D;
        diagnosticDynamicFrontLoad = 0D;
        diagnosticDynamicRearLoad = 0D;
        diagnosticLongitudinalAcceleration = 0D;
        diagnosticLateralAcceleration = 0D;
        diagnosticLongitudinalTransfer = 0D;
        diagnosticFrontLateralTransfer = 0D;
        diagnosticRearLateralTransfer = 0D;
        diagnosticNormalLoadSum = 0D;
        diagnosticContactPlaneY = 0D;
        diagnosticCenterOfMassHeight = 0D;
        diagnosticPartCount = 0;
        diagnosticNestedPartCount = 0;
        diagnosticSlipping = false;
        diagnosticAirborne = false;
        diagnosticHeightFromGeometry = false;
        for (int partIndex = 0; partIndex < 3; ++partIndex) {
            diagnosticLargestPartNames[partIndex] = null;
            diagnosticLargestPartMasses[partIndex] = 0D;
            diagnosticLargestPartX[partIndex] = 0D;
            diagnosticLargestPartY[partIndex] = 0D;
            diagnosticLargestPartZ[partIndex] = 0D;
        }
    }

    /**
     * Returns whether this definition belongs to the conventional road-vehicle
     * family targeted by the enhanced tire model. This deliberately does not
     * require a particular wheel count/layout, so compatible braking can still
     * be used by unusual wheeled road vehicles even when the full tire solver
     * cannot model their geometry.
     */
    boolean isEligibleForGroundPhysics(AEntityVehicleD_Moving vehicle) {
        if (vehicle.definition.motorized.isAircraft || vehicle.definition.motorized.isBlimp
                || vehicle.definition.motorized.isTrailer || vehicle.definition.motorized.maxTiltAngle > 0F
                || vehicle.definition.motorized.hasIncrementalThrottle
                || vehicle.definition.motorized.hasPermanentSkidSteer || vehicle.hasSkidSteerVar.isActive
                || vehicle.towedByConnection != null || !vehicle.towingConnections.isEmpty()
                || vehicle.lockedOnRoad || vehicle.groundDeviceCollective.getNumberBoxesInLiquid() > 0) {
            return false;
        }
        String vehicleSystemName = vehicle.definition.systemName == null ? "" : vehicle.definition.systemName;
        if (vehicleSystemName.toLowerCase(java.util.Locale.ROOT).contains("labrador")) {
            return false;
        }
        int activeWheelCount = 0;
        for (APart part : vehicle.allParts) {
            if (part instanceof PartGroundDevice) {
                PartGroundDevice groundDevice = (PartGroundDevice) part;
                if (groundDevice.isActiveVar.isActive && !groundDevice.isSpareVar.isActive) {
                    if (groundDevice.definition.ground.isTread || groundDevice.definition.ground.canFloat) {
                        return false;
                    }
                    if (groundDevice.definition.ground.isWheel) {
                        ++activeWheelCount;
                    }
                }
            }
        }
        // Two-contact vehicles are motorcycles/bicycles in the common MTS layouts.
        // They retain native braking even when a pack omits the lean-angle setting.
        return activeWheelCount > 2;
    }

    boolean supports(AEntityVehicleD_Moving vehicle) {
        // The advanced tire model is only for eligible road vehicles with a
        // supported multi-wheel layout. All other vehicles keep native MTS handling.
        if (!isEligibleForGroundPhysics(vehicle)
                || !vehicle.isValid || vehicle.outOfHealth || !Double.isFinite(vehicle.currentMass) || vehicle.currentMass <= 0D
                || vehicle.towedByConnection != null || !vehicle.towingConnections.isEmpty() || vehicle.lockedOnRoad
                || vehicle.groundDeviceCollective.getNumberBoxesInLiquid() > 0) {
            return false;
        }

        boolean captureDiagnostics = shouldEmitDiagnostics(vehicle);
        if (captureDiagnostics) {
            beginDiagnosticCapture(vehicle);
        }
        int wheelCount = 0;
        boolean hasFrontWheel = false;
        boolean hasRearWheel = false;
        boolean hasLeftWheel = false;
        boolean hasRightWheel = false;
        int frontLeftWheelCount = 0;
        int frontRightWheelCount = 0;
        int rearLeftWheelCount = 0;
        int rearRightWheelCount = 0;
        double minX = Double.POSITIVE_INFINITY;
        double maxX = Double.NEGATIVE_INFINITY;
        frontAxleZ = Double.NEGATIVE_INFINITY;
        rearAxleZ = Double.POSITIVE_INFINITY;
        for (APart part : vehicle.allParts) {
            if (part instanceof PartGroundDevice) {
                PartGroundDevice groundDevice = (PartGroundDevice) part;
                if (!groundDevice.isActiveVar.isActive || groundDevice.isSpareVar.isActive) {
                    continue;
                }
                // Some content packs add auxiliary ground devices (skids, floats,
                // or decorative/non-wheel contacts) alongside ordinary wheels. Ignore
                // those devices instead of rejecting the entire vehicle's tire model.
                // Any active tread or flotation contact classifies this as a
                // tracked/amphibious design. Do not mix it with the road-tire solver.
                if (groundDevice.definition.ground.isTread || groundDevice.definition.ground.canFloat) {
                    if (captureDiagnostics) {
                        clearDiagnosticWheelReferences();
                    }
                    return false;
                }
                if (!groundDevice.definition.ground.isWheel) {
                    continue;
                }
                Point3D point = groundDevice.wheelbasePoint;
                if (!Double.isFinite(point.x) || !Double.isFinite(point.y) || !Double.isFinite(point.z)
                        || Math.abs(point.x) <= 1.0E-4D || Math.abs(point.z) <= 1.0E-4D) {
                    if (captureDiagnostics) {
                        clearDiagnosticWheelReferences();
                    }
                    return false;
                }
                if (captureDiagnostics && diagnosticWheelCount < 4) {
                    int offset = diagnosticWheelCount * DIAGNOSTIC_FIELDS_PER_WHEEL;
                    diagnosticWheelData[offset + DIAGNOSTIC_X] = point.x;
                    diagnosticWheelData[offset + DIAGNOSTIC_Z] = point.z;
                    diagnosticWheelData[offset + DIAGNOSTIC_Y] = point.y;
                    diagnosticWheelData[offset + DIAGNOSTIC_LONGITUDINAL_MU] =
                            positiveFinite(groundDevice.motiveFrictionVar.currentValue);
                    diagnosticWheelData[offset + DIAGNOSTIC_LATERAL_MU] =
                            positiveFinite(groundDevice.lateralFrictionVar.currentValue);
                    diagnosticWheelParts[diagnosticWheelCount] = groundDevice;
                    diagnosticWheelReferencesActive = true;
                    ++diagnosticWheelCount;
                }
                ++wheelCount;
                hasFrontWheel |= point.z > 0;
                hasRearWheel |= point.z < 0;
                hasLeftWheel |= point.x > 0;
                hasRightWheel |= point.x < 0;
                if (point.z > 0) {
                    if (point.x > 0) {
                        ++frontLeftWheelCount;
                    } else {
                        ++frontRightWheelCount;
                    }
                } else if (point.x > 0) {
                    ++rearLeftWheelCount;
                } else {
                    ++rearRightWheelCount;
                }
                minX = Math.min(minX, point.x);
                maxX = Math.max(maxX, point.x);
                frontAxleZ = Math.max(frontAxleZ, point.z);
                rearAxleZ = Math.min(rearAxleZ, point.z);
            }
        }
        // Accept multi-wheel content packs (for example 6x6 and heavy vehicles) as long
        // as they provide at least one usable wheel in each chassis corner.  The force
        // solver distributes each corner's normal load across all contacting wheels there.
        if (wheelCount < 4 || !hasFrontWheel || !hasRearWheel || !hasLeftWheel || !hasRightWheel
                || frontLeftWheelCount == 0 || frontRightWheelCount == 0
                || rearLeftWheelCount == 0 || rearRightWheelCount == 0) {
            if (captureDiagnostics) {
                clearDiagnosticWheelReferences();
            }
            return false;
        }
        wheelbase = frontAxleZ - rearAxleZ;
        track = maxX - minX;
        if (!Double.isFinite(wheelbase) || !Double.isFinite(track) || wheelbase <= 0.25D || track <= 0.25D) {
            if (captureDiagnostics) {
                clearDiagnosticWheelReferences();
            }
            return false;
        }
        axleMidpointZ = (frontAxleZ + rearAxleZ) * 0.5D;
        if (captureDiagnostics) {
            double frontAxleXTotal = 0D;
            double frontAxleYTotal = 0D;
            double frontAxleZTotal = 0D;
            int frontAxleWheelCount = 0;
            double rearAxleXTotal = 0D;
            double rearAxleYTotal = 0D;
            double rearAxleZTotal = 0D;
            int rearAxleWheelCount = 0;
            for (int wheelIndex = 0; wheelIndex < diagnosticWheelCount; ++wheelIndex) {
                int offset = wheelIndex * DIAGNOSTIC_FIELDS_PER_WHEEL;
                if (diagnosticWheelData[offset + DIAGNOSTIC_Z] > 0D) {
                    frontAxleXTotal += diagnosticWheelData[offset + DIAGNOSTIC_X];
                    frontAxleYTotal += diagnosticWheelData[offset + DIAGNOSTIC_Y];
                    frontAxleZTotal += diagnosticWheelData[offset + DIAGNOSTIC_Z];
                    ++frontAxleWheelCount;
                } else {
                    rearAxleXTotal += diagnosticWheelData[offset + DIAGNOSTIC_X];
                    rearAxleYTotal += diagnosticWheelData[offset + DIAGNOSTIC_Y];
                    rearAxleZTotal += diagnosticWheelData[offset + DIAGNOSTIC_Z];
                    ++rearAxleWheelCount;
                }
            }
            if (frontAxleWheelCount > 0) {
                diagnosticFrontAxleX = frontAxleXTotal / frontAxleWheelCount;
                diagnosticFrontAxleY = frontAxleYTotal / frontAxleWheelCount;
                diagnosticFrontAxleCenterZ = frontAxleZTotal / frontAxleWheelCount;
            }
            if (rearAxleWheelCount > 0) {
                diagnosticRearAxleX = rearAxleXTotal / rearAxleWheelCount;
                diagnosticRearAxleY = rearAxleYTotal / rearAxleWheelCount;
                diagnosticRearAxleCenterZ = rearAxleZTotal / rearAxleWheelCount;
            }
            diagnosticFrontAxleZ = frontAxleZ;
            diagnosticRearAxleZ = rearAxleZ;
            diagnosticWheelbase = wheelbase;
        }

        massAccumulator.reset();
        for (APart part : vehicle.parts) {
            accumulatePartMass(part, false, vehicle, captureDiagnostics);
        }
        massAccumulator.finish(vehicle.currentMass);
        centerOfMassX = massAccumulator.centerX;
        centerOfMassY = massAccumulator.centerY;
        centerOfMassZ = massAccumulator.centerZ;
        centerOfMassZForLoad = clamp(centerOfMassZ, rearAxleZ, frontAxleZ);
        // MTS does not expose a chassis/fuel COM. Any mass absent from the part tree is kept at the vehicle origin.
        if (captureDiagnostics) {
            diagnosticMass = vehicle.currentMass;
            diagnosticPartOwnMass = massAccumulator.partMassTotal;
            diagnosticPartMassScale = massAccumulator.partMassScale;
            diagnosticResidualMass = massAccumulator.residualMass;
            diagnosticPartCount = massAccumulator.partCount;
            diagnosticNestedPartCount = massAccumulator.nestedPartCount;
            diagnosticCenterOfMassX = centerOfMassX;
            diagnosticCenterOfMassY = centerOfMassY;
            diagnosticCenterOfMassZ = massAccumulator.centerZ;
            diagnosticCenterOfMassZForLoad = centerOfMassZForLoad;
        }
        return true;
    }

    private double accumulatePartMass(APart part, boolean nested, AEntityVehicleD_Moving vehicle, boolean captureDiagnostics) {
        if (part == null || !part.isValid) {
            return 0D;
        }
        double childMassTotal = 0D;
        for (APart child : part.parts) {
            childMassTotal = saturatedAdd(childMassTotal, accumulatePartMass(child, true, vehicle, captureDiagnostics));
        }
        double subtreeMass = positiveFinite(part.getMass());
        double ownMass = calculateOwnPartMass(subtreeMass, childMassTotal);
        partCenter.set(part.position).subtract(vehicle.position).reOrigin(vehicle.orientation);
        massAccumulator.add(ownMass, partCenter.x, partCenter.y, partCenter.z, nested);
        if (captureDiagnostics && ownMass > 0D) {
            recordLargestPart(part, ownMass, partCenter.x, partCenter.y, partCenter.z);
        }
        return saturatedAdd(childMassTotal, ownMass);
    }

    private void recordLargestPart(APart part, double mass, double x, double y, double z) {
        String partName = part.placementDefinition.types == null || part.placementDefinition.types.isEmpty()
                ? "part" : part.placementDefinition.types.get(0);
        for (int index = 0; index < diagnosticLargestPartMasses.length; ++index) {
            if (mass > diagnosticLargestPartMasses[index]) {
                for (int shift = diagnosticLargestPartMasses.length - 1; shift > index; --shift) {
                    diagnosticLargestPartNames[shift] = diagnosticLargestPartNames[shift - 1];
                    diagnosticLargestPartMasses[shift] = diagnosticLargestPartMasses[shift - 1];
                    diagnosticLargestPartX[shift] = diagnosticLargestPartX[shift - 1];
                    diagnosticLargestPartY[shift] = diagnosticLargestPartY[shift - 1];
                    diagnosticLargestPartZ[shift] = diagnosticLargestPartZ[shift - 1];
                }
                diagnosticLargestPartNames[index] = partName;
                diagnosticLargestPartMasses[index] = mass;
                diagnosticLargestPartX[index] = x;
                diagnosticLargestPartY[index] = y;
                diagnosticLargestPartZ[index] = z;
                break;
            }
        }
    }

    Result apply(AEntityVehicleD_Moving vehicle, double appliedBrakingLongitudinalAcceleration) {
        boolean captureDiagnostics = shouldEmitDiagnostics(vehicle);
        if (captureDiagnostics && diagnosticCaptureTick != vehicle.ticksExisted) {
            beginDiagnosticCapture(vehicle);
        }
        double speedScale = vehicle.speedFactor * TICKS_PER_SECOND;
        if (vehicle.currentMass <= 0D || !Double.isFinite(vehicle.currentMass)
                || speedScale <= 0D || !Double.isFinite(speedScale)) {
            reset();
            return new Result(0D, false);
        }
        localVelocity.set(vehicle.motion).scale(speedScale).reOrigin(vehicle.orientation);
        if (!Double.isFinite(localVelocity.x) || !Double.isFinite(localVelocity.y) || !Double.isFinite(localVelocity.z)) {
            reset();
            return new Result(0D, false);
        }
        double longitudinalSpeed = localVelocity.z;
        double brakeDeceleration = Math.abs(appliedBrakingLongitudinalAcceleration);
        if (brakeDeceleration > 1.5D && Math.abs(longitudinalSpeed) > 4D) {
            brakeHoldSeconds = Math.min(2D, brakeHoldSeconds + DELTA_TIME);
        } else {
            brakeHoldSeconds = Math.max(0D, brakeHoldSeconds - DELTA_TIME * 3D);
        }

        int frontContacts = 0;
        int rearContacts = 0;
        int frontLeftContacts = 0;
        int frontRightContacts = 0;
        int rearLeftContacts = 0;
        int rearRightContacts = 0;
        for (int index = 0; index < motiveFrictionByCorner.length; ++index) {
            motiveFrictionByCorner[index] = 0D;
        }
        for (PartGroundDevice groundDevice : vehicle.groundDeviceCollective.groundedGroundDevices) {
            if (!isUsableContact(groundDevice)) {
                continue;
            }
            if (captureDiagnostics) {
                int diagnosticWheelIndex = findDiagnosticWheelIndex(groundDevice);
                if (diagnosticWheelIndex >= 0) {
                    diagnosticWheelContact[diagnosticWheelIndex] = true;
                    diagnosticLateralFriction[diagnosticWheelIndex] = positiveFinite(groundDevice.lateralFrictionVar.currentValue);
                }
            }
            boolean front = groundDevice.wheelbasePoint.z > 0D;
            double lateralPosition = groundDevice.wheelbasePoint.x;
            if (front) {
                ++frontContacts;
                if (lateralPosition > 1.0E-4D) {
                    ++frontLeftContacts;
                } else {
                    ++frontRightContacts;
                }
            } else {
                ++rearContacts;
                if (lateralPosition > 1.0E-4D) {
                    ++rearLeftContacts;
                } else {
                    ++rearRightContacts;
                }
            }
            int cornerIndex = front
                    ? lateralPosition > 1.0E-4D ? LOAD_FRONT_LEFT : LOAD_FRONT_RIGHT
                    : lateralPosition > 1.0E-4D ? LOAD_REAR_LEFT : LOAD_REAR_RIGHT;
            motiveFrictionByCorner[cornerIndex] += positiveFinite(groundDevice.motiveFrictionVar.currentValue);
        }

        if (frontContacts + rearContacts == 0) {
            previousLateralForces.clear();
            previousLongitudinalSpeed = 0D;
            previousLateralSpeed = 0D;
            hasPreviousVelocity = false;
            double yawDelta = Math.toDegrees(yawRate * DELTA_TIME);
            if (captureDiagnostics) {
                diagnosticContactCount = 0;
                diagnosticLongitudinalSpeed = longitudinalSpeed;
                diagnosticLateralSpeed = localVelocity.x;
                diagnosticYawRate = yawRate;
                diagnosticYawDelta = yawDelta;
                diagnosticStaticFrontLoad = 0D;
                diagnosticStaticRearLoad = 0D;
                diagnosticDynamicFrontLoad = 0D;
                diagnosticDynamicRearLoad = 0D;
                diagnosticLongitudinalAcceleration = 0D;
                diagnosticLateralAcceleration = 0D;
                diagnosticLongitudinalTransfer = 0D;
                diagnosticFrontLateralTransfer = 0D;
                diagnosticRearLateralTransfer = 0D;
                diagnosticNormalLoadSum = 0D;
                diagnosticAirborne = true;
                diagnosticSnapshotTick = vehicle.ticksExisted;
            }
            clearDiagnosticWheelReferences();
            return new Result(yawDelta, false);
        }
        if (vehicle.groundVelocity < 1.0E-4D) {
            reset();
            if (captureDiagnostics) {
                captureStoppedDiagnostics(vehicle, longitudinalSpeed, frontContacts, rearContacts,
                        frontLeftContacts, frontRightContacts, rearLeftContacts, rearRightContacts);
            }
            return new Result(0D, false);
        }

        boolean hasVelocityHistory = hasPreviousVelocity;
        double longitudinalAcceleration = hasVelocityHistory
                ? (longitudinalSpeed - previousLongitudinalSpeed) / DELTA_TIME : 0D;
        double lateralAcceleration = hasVelocityHistory
                ? (localVelocity.x - previousLateralSpeed) / DELTA_TIME + yawRate * longitudinalSpeed : 0D;
        previousLongitudinalSpeed = longitudinalSpeed;
        previousLateralSpeed = localVelocity.x;
        hasPreviousVelocity = true;
        if (!Double.isFinite(longitudinalAcceleration)) {
            longitudinalAcceleration = 0D;
        }
        if (!Double.isFinite(lateralAcceleration)) {
            lateralAcceleration = 0D;
        }
        if (captureDiagnostics) {
            diagnosticLongitudinalAcceleration = longitudinalAcceleration;
            diagnosticLateralAcceleration = lateralAcceleration;
        }

        ConfigGroundVehiclePhysics config = ConfigSystem.settings.groundVehiclePhysics;
        double stiffness = setting(config.lateralStiffness.value, 4D, 0D, 20D);
        double maxGrip = setting(config.maxLateralGrip.value, 1D, 0D, 3D);
        double riseRate = setting(config.lateralForceRiseRate.value, 0.65D, 0.01D, 1D);
        double fallRate = setting(config.lateralForceFallRate.value, 0.9D, 0.01D, 1D);
        double loadTransfer = setting(config.loadTransfer.value, 0.4D, 0D, 3D);
        double fallbackCenterOfMassHeight = setting(config.fallbackCenterOfMassHeight.value, 0.5D, 0D, 10D);
        double coastStability = setting(config.coastStability.value, 0.08D, 0D, 1D);
        double understeer = setting(config.understeer.value, 0.08D, 0D, 0.9D);
        double oversteer = setting(config.oversteer.value, 0D, 0D, 0.9D);

        Iterator<PartGroundDevice> forceIterator = previousLateralForces.keySet().iterator();
        while (forceIterator.hasNext()) {
            PartGroundDevice groundDevice = forceIterator.next();
            if (!groundDevice.isValid || !vehicle.groundDeviceCollective.groundedGroundDevices.contains(groundDevice)
                    || !isUsableContact(groundDevice)) {
                forceIterator.remove();
            }
        }

        double travelDirection = Math.abs(longitudinalSpeed) > 0.2D
                ? Math.signum(longitudinalSpeed) : vehicle.goingInReverse ? -1D : 1D;
        double gravityAcceleration = -GRAVITY * speedScale / TICKS_PER_SECOND
                * positiveFinite(((EntityVehicleF_Physics) vehicle).gravityFactorVar.currentValue) * vehicle.headingVector.y;
        double driveAcceleration = Math.max(0D, (longitudinalAcceleration - gravityAcceleration
                - appliedBrakingLongitudinalAcceleration) * travelDirection);
        if (!Double.isFinite(driveAcceleration)) {
            driveAcceleration = 0D;
        }
        double throttle = setting(Math.abs(((AEntityVehicleE_Powered) vehicle).throttleVar.currentValue), 0D, 0D, 1D);
        // MTS exposes aggregate engine output, not force at each driven wheel. Estimate only the positive,
        // throttle-correlated residual after removing gravity along the vehicle axis and known braking.
        // Drag and external impacts cannot be separated from this residual, so only half is assigned to propulsion.
        double estimatedPropulsionForce = positiveFinite(vehicle.currentMass * driveAcceleration * throttle * 0.5D);
        double estimatedBrakingForce = positiveFinite(Math.abs(appliedBrakingLongitudinalAcceleration) * vehicle.currentMass);
        double estimatedNetLongitudinalForce = estimatedPropulsionForce - estimatedBrakingForce;
        updateCenterOfMassHeight(vehicle, frontContacts, rearContacts, fallbackCenterOfMassHeight);
        calculateNormalLoads(vehicle.currentMass, centerOfMassZForLoad, rearAxleZ, frontAxleZ, track,
                longitudinalAcceleration, lateralAcceleration, centerOfMassHeight, loadTransfer,
                frontLeftContacts > 0, frontRightContacts > 0, rearLeftContacts > 0, rearRightContacts > 0,
                normalLoadResult);
        if (normalLoadResult[LOAD_CONTACT_COUNT] == 0D || normalLoadResult[LOAD_SUM] <= 0D
                || !Double.isFinite(normalLoadResult[LOAD_SUM])) {
            reset();
            return new Result(0D, false);
        }
        if (captureDiagnostics) {
            diagnosticStaticFrontLoad = normalLoadResult[LOAD_STATIC_FRONT];
            diagnosticStaticRearLoad = normalLoadResult[LOAD_STATIC_REAR];
            diagnosticDynamicFrontLoad = normalLoadResult[LOAD_DYNAMIC_FRONT];
            diagnosticDynamicRearLoad = normalLoadResult[LOAD_DYNAMIC_REAR];
            diagnosticLongitudinalTransfer = normalLoadResult[LOAD_LONGITUDINAL_TRANSFER];
            diagnosticFrontLateralTransfer = normalLoadResult[LOAD_LATERAL_FRONT_TRANSFER];
            diagnosticRearLateralTransfer = normalLoadResult[LOAD_LATERAL_REAR_TRANSFER];
            diagnosticNormalLoadSum = normalLoadResult[LOAD_SUM];
            diagnosticContactPlaneY = contactPlaneY;
            diagnosticCenterOfMassHeight = centerOfMassHeight;
            diagnosticHeightFromGeometry = heightFromGeometry;
        }
        // Use average longitudinal friction per corner.  Multiple wheels at one corner
        // share that corner's normal load instead of each receiving the full axle load.
        double frontLeftAverageMotiveFriction = frontLeftContacts > 0
                ? motiveFrictionByCorner[LOAD_FRONT_LEFT] / frontLeftContacts : 0D;
        double frontRightAverageMotiveFriction = frontRightContacts > 0
                ? motiveFrictionByCorner[LOAD_FRONT_RIGHT] / frontRightContacts : 0D;
        double rearLeftAverageMotiveFriction = rearLeftContacts > 0
                ? motiveFrictionByCorner[LOAD_REAR_LEFT] / rearLeftContacts : 0D;
        double rearRightAverageMotiveFriction = rearRightContacts > 0
                ? motiveFrictionByCorner[LOAD_REAR_RIGHT] / rearRightContacts : 0D;
        double frontLongitudinalCapacity = frontLeftAverageMotiveFriction * normalLoadResult[LOAD_FRONT_LEFT]
                + frontRightAverageMotiveFriction * normalLoadResult[LOAD_FRONT_RIGHT];
        double rearLongitudinalCapacity = rearLeftAverageMotiveFriction * normalLoadResult[LOAD_REAR_LEFT]
                + rearRightAverageMotiveFriction * normalLoadResult[LOAD_REAR_RIGHT];
        double totalLongitudinalCapacity = frontLongitudinalCapacity + rearLongitudinalCapacity;
        if (!Double.isFinite(totalLongitudinalCapacity) || !Double.isFinite(frontLongitudinalCapacity)
                || !Double.isFinite(rearLongitudinalCapacity)) {
            reset();
            return new Result(0D, false);
        }
        //Passenger-car brake systems are front biased.  Dynamic load transfer reduces
        //rear axle capacity, so the fixed brake split naturally saturates the rear tires
        //earlier during hard stops instead of treating all four tires as one grip pool.
        double frontBrakeBias = setting(config.frontBrakeBias.value, 0.68D, 0.5D, 0.9D);
        double frontLongitudinalForce = estimatedPropulsionForce * 0.5D - estimatedBrakingForce * frontBrakeBias;
        double rearLongitudinalForce = estimatedPropulsionForce * 0.5D - estimatedBrakingForce * (1D - frontBrakeBias);

        double steeringAngle = Math.toRadians(vehicle.getSteeringAngle() * 45D);
        double steeringSin = Math.sin(steeringAngle);
        double steeringCos = Math.cos(steeringAngle);
        double totalForceX = 0D;
        double totalForceZ = 0D;
        double yawMoment = 0D;
        boolean slipping = false;

        for (PartGroundDevice groundDevice : vehicle.groundDeviceCollective.groundedGroundDevices) {
            if (!isUsableContact(groundDevice)) {
                continue;
            }
            Point3D point = groundDevice.wheelbasePoint;
            boolean front = point.z > 0D;
            int normalLoadIndex = front
                    ? point.x > 0D ? LOAD_FRONT_LEFT : LOAD_FRONT_RIGHT
                    : point.x > 0D ? LOAD_REAR_LEFT : LOAD_REAR_RIGHT;
            int wheelsAtCorner = normalLoadIndex == LOAD_FRONT_LEFT ? frontLeftContacts
                    : normalLoadIndex == LOAD_FRONT_RIGHT ? frontRightContacts
                    : normalLoadIndex == LOAD_REAR_LEFT ? rearLeftContacts : rearRightContacts;
            double normalLoad = wheelsAtCorner > 0 ? normalLoadResult[normalLoadIndex] / wheelsAtCorner : 0D;

            double pointVelocityX = localVelocity.x + yawRate * (point.z - centerOfMassZ);
            double pointVelocityZ = localVelocity.z - yawRate * (point.x - centerOfMassX);
            double wheelSin = front ? steeringSin : 0D;
            double wheelCos = front ? steeringCos : 1D;
            double wheelLongitudinalSpeed = pointVelocityX * wheelSin + pointVelocityZ * wheelCos;
            double wheelLateralSpeed = pointVelocityX * wheelCos - pointVelocityZ * wheelSin;

            double motiveFriction = positiveFinite(groundDevice.motiveFrictionVar.currentValue);
            double longitudinalCapacity = motiveFriction * normalLoad;
            double lateralMu = positiveFinite(groundDevice.lateralFrictionVar.currentValue) * maxGrip
                    * (front ? 1D - understeer : 1D - oversteer);
            double baseLateralCapacity = lateralMu * normalLoad;
            if (!Double.isFinite(longitudinalCapacity) || !Double.isFinite(baseLateralCapacity)) {
                reset();
                return new Result(0D, false);
            }
            // MTS exposes aggregate drive output, so estimate axle-wise longitudinal tire use.
            // Braking is split front/rear for grip accounting only; longitudinal motion is still
            // changed by the native MTS brake calculation above.
            double axleLongitudinalCapacity = front ? frontLongitudinalCapacity : rearLongitudinalCapacity;
            double axleLongitudinalForce = front ? frontLongitudinalForce : rearLongitudinalForce;
            double axleUtilization = axleLongitudinalCapacity > 0D
                    ? Math.min(1D, Math.abs(axleLongitudinalForce) / axleLongitudinalCapacity) : 0D;
            double longitudinalForceEstimate = axleLongitudinalCapacity > 0D
                    ? axleLongitudinalForce * longitudinalCapacity / axleLongitudinalCapacity : 0D;
            double longitudinalUse = longitudinalCapacity > 0D
                    ? (front ? Math.min(axleUtilization, 0.65D) : axleUtilization) : 0D;
            // The aggregate MTS brake estimate is intentionally conservative and can
            // exceed the front axle's share of tire capacity during a hard stop.  Do not
            // interpret that estimate as a fully locked front axle: real brake systems
            // retain steering authority at the front while the rear approaches saturation.
            // Keep a minimum front lateral reserve; let rear utilization reach the friction
            // limit so braking oversteer develops at the rear rather than locking the nose.
            double lateralCapacity = calculateLateralCapacity(baseLateralCapacity, longitudinalUse);
            if (captureDiagnostics) {
                int diagnosticWheelIndex = findDiagnosticWheelIndex(groundDevice);
                if (diagnosticWheelIndex >= 0) {
                    int offset = diagnosticWheelIndex * DIAGNOSTIC_FIELDS_PER_WHEEL;
                    diagnosticWheelData[offset + DIAGNOSTIC_NORMAL_LOAD] = normalLoad;
                    diagnosticWheelData[offset + DIAGNOSTIC_LONGITUDINAL_FORCE] = longitudinalForceEstimate;
                    diagnosticWheelData[offset + DIAGNOSTIC_LATERAL_MU] = lateralMu;
                    diagnosticWheelData[offset + DIAGNOSTIC_LONGITUDINAL_USE] = longitudinalUse;
                    diagnosticWheelData[offset + DIAGNOSTIC_LATERAL_CAPACITY] = lateralCapacity;
                    diagnosticWheelData[offset + DIAGNOSTIC_CONTACT] = 1D;
                }
            }

            double direction = wheelLongitudinalSpeed < 0D
                    || (Math.abs(wheelLongitudinalSpeed) <= 0.2D && vehicle.goingInReverse) ? -1D : 1D;
            double slipAngle = calculateSlipAngle(wheelLongitudinalSpeed, wheelLateralSpeed, direction);
            double targetForce = Math.abs(wheelLongitudinalSpeed) < 0.2D || lateralCapacity == 0D
                    ? 0D : calculateLateralTargetForce(lateralCapacity, stiffness, slipAngle, direction);
            boolean hasForceHistory = previousLateralForces.containsKey(groundDevice);
            double previousForce = hasForceHistory ? previousLateralForces.get(groundDevice) : 0D;
            double lateralForce = smoothLateralForce(previousForce, hasForceHistory, targetForce, lateralCapacity, riseRate, fallRate);
            if (groundDevice.isValid) {
                previousLateralForces.put(groundDevice, lateralForce);
            } else {
                previousLateralForces.remove(groundDevice);
            }
            if (captureDiagnostics) {
                int diagnosticWheelIndex = findDiagnosticWheelIndex(groundDevice);
                if (diagnosticWheelIndex >= 0) {
                    int offset = diagnosticWheelIndex * DIAGNOSTIC_FIELDS_PER_WHEEL;
                    double lateralUse = baseLateralCapacity > 0D
                            ? Math.min(1D, Math.abs(lateralForce) / baseLateralCapacity) : 0D;
                    double combinedUse = calculateCombinedUse(longitudinalUse, lateralUse);
                    boolean wheelSlipping = Math.abs(slipAngle) > 0.12D && combinedUse >= 0.85D && Math.abs(wheelLongitudinalSpeed) > 1D;
                    diagnosticWheelData[offset + DIAGNOSTIC_LATERAL_FORCE] = lateralForce;
                    diagnosticWheelData[offset + DIAGNOSTIC_SLIP_ANGLE] = slipAngle;
                    diagnosticWheelData[offset + DIAGNOSTIC_LATERAL_USE] = lateralUse;
                    diagnosticWheelData[offset + DIAGNOSTIC_COMBINED_USE] = combinedUse;
                    diagnosticWheelData[offset + DIAGNOSTIC_SATURATED] = combinedUse >= 0.99D ? 1D : 0D;
                    diagnosticWheelData[offset + DIAGNOSTIC_WHEEL_SLIPPING] = wheelSlipping ? 1D : 0D;
                }
            }

            double forceX = lateralForce * wheelCos;
            double forceZ = -lateralForce * wheelSin;
            totalForceX += forceX;
            totalForceZ += forceZ;
            yawMoment += (point.z - centerOfMassZ) * forceX - (point.x - centerOfMassX) * forceZ;
            // Report the onset of a controllable slide, not only an extreme tire breakaway.
            double lateralUse = baseLateralCapacity > 0D
                    ? Math.min(1D, Math.abs(lateralForce) / baseLateralCapacity) : 0D;
            double combinedUse = calculateCombinedUse(longitudinalUse, lateralUse);
            if (Math.abs(slipAngle) > 0.12D && combinedUse >= 0.85D
                    && Math.abs(wheelLongitudinalSpeed) > 1D) {
                slipping = true;
            }
        }

        if (Double.isFinite(totalForceX) && Double.isFinite(totalForceZ)) {
            worldForce.set(totalForceX, 0D, totalForceZ).rotate(vehicle.orientation);
            double forceMotionScale = 1D / vehicle.currentMass / (400D * vehicle.speedFactor);
            if (!Double.isFinite(forceMotionScale)) {
                reset();
                return new Result(0D, false);
            }
            worldForce.scale(forceMotionScale);
            if (!Double.isFinite(worldForce.x) || !Double.isFinite(worldForce.y) || !Double.isFinite(worldForce.z)) {
                reset();
                return new Result(0D, false);
            }
            if (!Double.isFinite(vehicle.motion.x + worldForce.x) || !Double.isFinite(vehicle.motion.y + worldForce.y)
                    || !Double.isFinite(vehicle.motion.z + worldForce.z)) {
                reset();
                return new Result(0D, false);
            }
            vehicle.motion.add(worldForce);
        }

        double centerOffsetFromAxleMidpoint = centerOfMassZ - axleMidpointZ;
        double yawInertia = vehicle.currentMass
                * ((wheelbase * wheelbase + track * track) / 12D + centerOffsetFromAxleMidpoint * centerOffsetFromAxleMidpoint
                        + centerOfMassX * centerOfMassX);
        double yawAcceleration = yawInertia > 0D ? yawMoment / yawInertia : 0D;
        yawAcceleration = Double.isFinite(yawAcceleration) ? yawAcceleration : 0D;

        // Tire forces create the physical yaw moment, but the steering geometry also
        // defines the no-slip turn rate. Blend toward that rate so the body responds
        // promptly to steering while lateral tire slip can still override it.
        double targetSteeringYawRate = longitudinalSpeed * Math.tan(steeringAngle) / wheelbase;
        targetSteeringYawRate = clamp(Double.isFinite(targetSteeringYawRate) ? targetSteeringYawRate : 0D,
                -MAX_YAW_RATE, MAX_YAW_RATE);
        double steeringYawAcceleration = clamp((targetSteeringYawRate - yawRate) * 0.15D, -1.0D, 1.0D);
        yawAcceleration += steeringYawAcceleration;
        yawAcceleration = clamp(yawAcceleration, -MAX_YAW_ACCELERATION, MAX_YAW_ACCELERATION);
        yawRate = clamp(yawRate + yawAcceleration * DELTA_TIME, -MAX_YAW_RATE, MAX_YAW_RATE);
        if (Math.abs(((AEntityVehicleE_Powered) vehicle).throttleVar.currentValue) < 0.05D) {
            yawRate *= 1D - coastStability;
        }
        double yawDelta = Math.toDegrees(yawRate * DELTA_TIME);
        if (captureDiagnostics) {
            diagnosticContactCount = frontContacts + rearContacts;
            diagnosticLongitudinalSpeed = longitudinalSpeed;
            diagnosticLateralSpeed = localVelocity.x;
            diagnosticYawRate = yawRate;
            diagnosticYawDelta = yawDelta;
            diagnosticLateralForce = totalForceX;
            diagnosticYawMoment = yawMoment;
            diagnosticSlipping = slipping && vehicle.velocity > 0.75D;
            diagnosticAirborne = false;
            diagnosticSnapshotTick = vehicle.ticksExisted;
        }
        boolean tireNoise = slipping || (brakeHoldSeconds > 0.30D && brakeDeceleration > 4D);
        if (tireNoise && vehicle.world.isClient() && Math.abs(longitudinalSpeed) > 5D
                && (lastSkidSoundTick == Long.MIN_VALUE || vehicle.ticksExisted - lastSkidSoundTick >= 8L)) {
            InterfaceManager.soundInterface.playQuickSound(new SoundInstance(vehicle, "wheel_skidding"));
            lastSkidSoundTick = vehicle.ticksExisted;
        }
        clearDiagnosticWheelReferences();
        return new Result(yawDelta, slipping);
    }

    private int findDiagnosticWheelIndex(PartGroundDevice groundDevice) {
        for (int wheelIndex = 0; wheelIndex < diagnosticWheelCount; ++wheelIndex) {
            if (diagnosticWheelParts[wheelIndex] == groundDevice) {
                return wheelIndex;
            }
        }
        return -1;
    }

    private void clearDiagnosticWheelReferences() {
        if (diagnosticWheelReferencesActive) {
            for (int wheelIndex = 0; wheelIndex < diagnosticWheelParts.length; ++wheelIndex) {
                diagnosticWheelParts[wheelIndex] = null;
            }
            diagnosticWheelReferencesActive = false;
        }
    }

    private void captureStoppedDiagnostics(AEntityVehicleD_Moving vehicle, double longitudinalSpeed, int frontContacts,
            int rearContacts, int frontLeftContacts, int frontRightContacts, int rearLeftContacts, int rearRightContacts) {
        double fallbackHeight = setting(ConfigSystem.settings.groundVehiclePhysics.fallbackCenterOfMassHeight.value, 0.5D, 0D, 10D);
        updateCenterOfMassHeight(vehicle, frontContacts, rearContacts, fallbackHeight);
        centerOfMassZForLoad = clamp(centerOfMassZ, rearAxleZ, frontAxleZ);
        calculateNormalLoads(vehicle.currentMass, centerOfMassZForLoad, rearAxleZ, frontAxleZ, track,
                0D, 0D, centerOfMassHeight,
                setting(ConfigSystem.settings.groundVehiclePhysics.loadTransfer.value, 0.4D, 0D, 3D),
                frontLeftContacts > 0, frontRightContacts > 0, rearLeftContacts > 0, rearRightContacts > 0,
                normalLoadResult);
        diagnosticStaticFrontLoad = normalLoadResult[LOAD_STATIC_FRONT];
        diagnosticStaticRearLoad = normalLoadResult[LOAD_STATIC_REAR];
        diagnosticDynamicFrontLoad = normalLoadResult[LOAD_DYNAMIC_FRONT];
        diagnosticDynamicRearLoad = normalLoadResult[LOAD_DYNAMIC_REAR];
        diagnosticLongitudinalAcceleration = 0D;
        diagnosticLateralAcceleration = 0D;
        diagnosticLongitudinalTransfer = 0D;
        diagnosticFrontLateralTransfer = 0D;
        diagnosticRearLateralTransfer = 0D;
        diagnosticNormalLoadSum = normalLoadResult[LOAD_SUM];
        diagnosticContactPlaneY = contactPlaneY;
        diagnosticCenterOfMassHeight = centerOfMassHeight;
        diagnosticHeightFromGeometry = heightFromGeometry;
        double maxGrip = setting(ConfigSystem.settings.groundVehiclePhysics.maxLateralGrip.value, 1D, 0D, 3D);
        double understeer = setting(ConfigSystem.settings.groundVehiclePhysics.understeer.value, 0.12D, 0D, 0.9D);
        double oversteer = setting(ConfigSystem.settings.groundVehiclePhysics.oversteer.value, 0.08D, 0D, 0.9D);
        for (int wheelIndex = 0; wheelIndex < diagnosticWheelCount; ++wheelIndex) {
            int offset = wheelIndex * DIAGNOSTIC_FIELDS_PER_WHEEL;
            boolean front = diagnosticWheelData[offset + DIAGNOSTIC_Z] > 0D;
            boolean left = diagnosticWheelData[offset + DIAGNOSTIC_X] > 0D;
            int loadIndex = front
                    ? left ? LOAD_FRONT_LEFT : LOAD_FRONT_RIGHT
                    : left ? LOAD_REAR_LEFT : LOAD_REAR_RIGHT;
            double normalLoad = diagnosticWheelContact[wheelIndex] ? normalLoadResult[loadIndex] : 0D;
            double lateralMu = diagnosticLateralFriction[wheelIndex] * maxGrip * (front ? 1D - understeer : 1D - oversteer);
            diagnosticWheelData[offset + DIAGNOSTIC_NORMAL_LOAD] = normalLoad;
            diagnosticWheelData[offset + DIAGNOSTIC_LONGITUDINAL_FORCE] = 0D;
            diagnosticWheelData[offset + DIAGNOSTIC_LATERAL_FORCE] = 0D;
            diagnosticWheelData[offset + DIAGNOSTIC_LATERAL_MU] = lateralMu;
            diagnosticWheelData[offset + DIAGNOSTIC_SLIP_ANGLE] = 0D;
            diagnosticWheelData[offset + DIAGNOSTIC_LONGITUDINAL_USE] = 0D;
            diagnosticWheelData[offset + DIAGNOSTIC_LATERAL_USE] = 0D;
            diagnosticWheelData[offset + DIAGNOSTIC_COMBINED_USE] = 0D;
            diagnosticWheelData[offset + DIAGNOSTIC_LATERAL_CAPACITY] = lateralMu * normalLoad;
            diagnosticWheelData[offset + DIAGNOSTIC_SATURATED] = 0D;
            diagnosticWheelData[offset + DIAGNOSTIC_WHEEL_SLIPPING] = 0D;
            diagnosticWheelData[offset + DIAGNOSTIC_CONTACT] = diagnosticWheelContact[wheelIndex] ? 1D : 0D;
        }
        diagnosticContactCount = (int) normalLoadResult[LOAD_CONTACT_COUNT];
        diagnosticLongitudinalSpeed = longitudinalSpeed;
        diagnosticLateralSpeed = localVelocity.x;
        diagnosticYawRate = 0D;
        diagnosticYawDelta = 0D;
        diagnosticSlipping = false;
        diagnosticAirborne = false;
        diagnosticSnapshotTick = vehicle.ticksExisted;
    }

    private void updateCenterOfMassHeight(AEntityVehicleD_Moving vehicle, int frontContacts, int rearContacts, double fallbackHeight) {
        double frontContactY = vehicle.groundDeviceCollective.getContactPointY(true);
        double rearContactY = vehicle.groundDeviceCollective.getContactPointY(false);
        contactPlaneY = 0D;
        int contactPlaneCount = 0;
        if (frontContacts > 0 && Double.isFinite(frontContactY)) {
            contactPlaneY += frontContactY;
            ++contactPlaneCount;
        }
        if (rearContacts > 0 && Double.isFinite(rearContactY)) {
            contactPlaneY += rearContactY;
            ++contactPlaneCount;
        }
        heightFromGeometry = contactPlaneCount > 0;
        if (heightFromGeometry) {
            contactPlaneY /= contactPlaneCount;
            centerOfMassHeight = Math.max(0D, centerOfMassY - contactPlaneY);
        } else {
            contactPlaneY = 0D;
            centerOfMassHeight = fallbackHeight;
        }
        if (!Double.isFinite(centerOfMassHeight)) {
            contactPlaneY = 0D;
            centerOfMassHeight = fallbackHeight;
            heightFromGeometry = false;
        }
    }

    static double calculateOwnPartMass(double subtreeMass, double childMassTotal) {
        if (!Double.isFinite(subtreeMass) || subtreeMass <= 0D
                || !Double.isFinite(childMassTotal) || childMassTotal < 0D
                || childMassTotal >= subtreeMass) {
            return 0D;
        }
        return subtreeMass - childMassTotal;
    }

    static void calculateNormalLoads(double mass, double centerOfMassZ, double rearAxleZ, double frontAxleZ,
            double track, double longitudinalAcceleration, double lateralAcceleration, double centerOfMassHeight,
            double loadTransfer, boolean frontLeftContact, boolean frontRightContact,
            boolean rearLeftContact, boolean rearRightContact, double[] result) {
        if (result == null || result.length < LOAD_RESULT_SIZE) {
            return;
        }
        for (int index = 0; index < LOAD_RESULT_SIZE; ++index) {
            result[index] = 0D;
        }
        int frontContacts = (frontLeftContact ? 1 : 0) + (frontRightContact ? 1 : 0);
        int rearContacts = (rearLeftContact ? 1 : 0) + (rearRightContact ? 1 : 0);
        int contactCount = frontContacts + rearContacts;
        if (contactCount == 0 || !Double.isFinite(mass) || mass <= 0D
                || !Double.isFinite(frontAxleZ) || !Double.isFinite(rearAxleZ)
                || !Double.isFinite(track) || track <= 0D || frontAxleZ <= rearAxleZ) {
            return;
        }
        double totalLoad = mass * GRAVITY;
        if (!Double.isFinite(totalLoad) || totalLoad <= 0D) {
            return;
        }
        double wheelbase = frontAxleZ - rearAxleZ;
        if (!Double.isFinite(wheelbase) || wheelbase <= 0D) {
            return;
        }
        double comFraction = Double.isFinite(centerOfMassZ)
                ? clamp((centerOfMassZ - rearAxleZ) / wheelbase, 0D, 1D) : 0.5D;
        double frontStaticLoad = totalLoad * comFraction;
        double rearStaticLoad = totalLoad - frontStaticLoad;
        if (frontContacts == 0) {
            frontStaticLoad = 0D;
            rearStaticLoad = totalLoad;
        } else if (rearContacts == 0) {
            frontStaticLoad = totalLoad;
            rearStaticLoad = 0D;
        }
        result[LOAD_STATIC_FRONT] = frontStaticLoad;
        result[LOAD_STATIC_REAR] = rearStaticLoad;

        double height = Double.isFinite(centerOfMassHeight) ? Math.max(0D, centerOfMassHeight) : 0D;
        double transferFactor = Double.isFinite(loadTransfer) ? clamp(loadTransfer, 0D, 3D) : 0D;
        double longitudinalTransfer = transferFactor * mass * longitudinalAcceleration * height / wheelbase;
        double maxLongitudinalTransfer = Math.min(frontStaticLoad, rearStaticLoad) * 0.9D;
        longitudinalTransfer = finiteTransfer(longitudinalTransfer, maxLongitudinalTransfer);
        double frontLoad = Math.max(0D, frontStaticLoad - longitudinalTransfer);
        double rearLoad = Math.max(0D, rearStaticLoad + longitudinalTransfer);
        result[LOAD_DYNAMIC_FRONT] = frontLoad;
        result[LOAD_DYNAMIC_REAR] = rearLoad;
        result[LOAD_LONGITUDINAL_TRANSFER] = longitudinalTransfer;

        double frontLateralTransfer = calculateLateralTransfer(frontLoad, lateralAcceleration, height, track, transferFactor,
                frontLeftContact && frontRightContact);
        double rearLateralTransfer = calculateLateralTransfer(rearLoad, lateralAcceleration, height, track, transferFactor,
                rearLeftContact && rearRightContact);
        result[LOAD_LATERAL_FRONT_TRANSFER] = frontLateralTransfer;
        result[LOAD_LATERAL_REAR_TRANSFER] = rearLateralTransfer;
        if (frontLeftContact && frontRightContact) {
            result[LOAD_FRONT_LEFT] = frontLoad * 0.5D - frontLateralTransfer;
            result[LOAD_FRONT_RIGHT] = frontLoad * 0.5D + frontLateralTransfer;
        } else if (frontLeftContact) {
            result[LOAD_FRONT_LEFT] = frontLoad;
        } else if (frontRightContact) {
            result[LOAD_FRONT_RIGHT] = frontLoad;
        }
        if (rearLeftContact && rearRightContact) {
            result[LOAD_REAR_LEFT] = rearLoad * 0.5D - rearLateralTransfer;
            result[LOAD_REAR_RIGHT] = rearLoad * 0.5D + rearLateralTransfer;
        } else if (rearLeftContact) {
            result[LOAD_REAR_LEFT] = rearLoad;
        } else if (rearRightContact) {
            result[LOAD_REAR_RIGHT] = rearLoad;
        }
        result[LOAD_SUM] = result[LOAD_FRONT_LEFT] + result[LOAD_FRONT_RIGHT]
                + result[LOAD_REAR_LEFT] + result[LOAD_REAR_RIGHT];
        result[LOAD_CONTACT_COUNT] = contactCount;
    }

    private static double calculateLateralTransfer(double axleLoad, double lateralAcceleration, double height,
            double track, double transferFactor, boolean bothSidesContact) {
        if (!bothSidesContact || axleLoad <= 0D) {
            return 0D;
        }
        double transfer = transferFactor * (axleLoad / GRAVITY) * lateralAcceleration * height / (2D * track);
        return finiteTransfer(transfer, axleLoad * 0.45D);
    }

    private static double finiteTransfer(double transfer, double maximumMagnitude) {
        if (!Double.isFinite(transfer)) {
            transfer = Double.isNaN(transfer) ? 0D : Math.copySign(maximumMagnitude, transfer);
        }
        return clamp(transfer, -maximumMagnitude, maximumMagnitude);
    }

    static double calculateSlipAngle(double wheelLongitudinalSpeed, double wheelLateralSpeed, double direction) {
        return Math.atan2(wheelLateralSpeed * direction, Math.max(Math.abs(wheelLongitudinalSpeed), 0.25D));
    }

    static double calculateLateralTargetForce(double lateralCapacity, double stiffness, double slipAngle, double direction) {
        return -lateralCapacity * Math.tanh(stiffness * slipAngle) * direction;
    }

    static double calculateLateralCapacity(double baseLateralCapacity, double longitudinalUse) {
        if (!Double.isFinite(baseLateralCapacity) || baseLateralCapacity <= 0D) {
            return 0D;
        }
        double normalizedLongitudinalUse = Double.isFinite(longitudinalUse)
                ? clamp(Math.abs(longitudinalUse), 0D, 1D) : 1D;
        return baseLateralCapacity * Math.sqrt(Math.max(0D,
                1D - normalizedLongitudinalUse * normalizedLongitudinalUse));
    }

    static double calculateCombinedUse(double longitudinalUse, double lateralUse) {
        if (!Double.isFinite(longitudinalUse) || !Double.isFinite(lateralUse)) {
            return 1D;
        }
        double normalizedLongitudinalUse = clamp(Math.abs(longitudinalUse), 0D, 1D);
        double normalizedLateralUse = clamp(Math.abs(lateralUse), 0D, 1D);
        return Math.min(1D, Math.sqrt(normalizedLongitudinalUse * normalizedLongitudinalUse
                + normalizedLateralUse * normalizedLateralUse));
    }

    static double smoothLateralForce(double previousForce, boolean hasHistory, double targetForce,
            double lateralCapacity, double riseRate, double fallRate) {
        if (!Double.isFinite(previousForce) || !Double.isFinite(targetForce)
                || !Double.isFinite(lateralCapacity) || lateralCapacity <= 0D) {
            return 0D;
        }
        double lateralForce;
        if (previousForce != 0D && targetForce != 0D && Math.signum(previousForce) != Math.signum(targetForce)) {
            double decayedForce = Math.abs(previousForce) * (1D - fallRate);
            lateralForce = decayedForce < Math.max(1.0E-6D, lateralCapacity * 0.01D)
                    ? 0D : Math.copySign(decayedForce, previousForce);
        } else {
            double forceRate = !hasHistory ? Math.min(riseRate, 0.2D)
                    : Math.abs(targetForce) > Math.abs(previousForce) ? riseRate : fallRate;
            lateralForce = previousForce + (targetForce - previousForce) * forceRate;
        }
        return clamp(lateralForce, -lateralCapacity, lateralCapacity);
    }

    private static double saturatedAdd(double first, double second) {
        if (!Double.isFinite(first) || !Double.isFinite(second) || first > Double.MAX_VALUE - second) {
            return Double.MAX_VALUE;
        }
        return first + second;
    }

    private static boolean isUsableContact(PartGroundDevice groundDevice) {
        return groundDevice.isValid && groundDevice.isActiveVar.isActive && !groundDevice.isSpareVar.isActive
                && groundDevice.definition.ground.isWheel && !groundDevice.definition.ground.isTread
                && !groundDevice.definition.ground.canFloat;
    }

    private static double positiveFinite(double value) {
        return Double.isFinite(value) && value > 0D ? value : 0D;
    }

    private static double setting(double value, double defaultValue, double minimum, double maximum) {
        return Double.isNaN(value) || Double.isInfinite(value) ? defaultValue : clamp(value, minimum, maximum);
    }

    private static double clamp(double value, double minimum, double maximum) {
        return Math.max(minimum, Math.min(maximum, value));
    }

    static final class MassAccumulator {
        private double maximumPartMass;
        private double normalizedPartMass;
        private double weightedX;
        private double weightedY;
        private double weightedZ;
        double partMassTotal;
        double partMassScale;
        double residualMass;
        double centerX;
        double centerY;
        double centerZ;
        int partCount;
        int nestedPartCount;

        void reset() {
            maximumPartMass = 0D;
            normalizedPartMass = 0D;
            weightedX = 0D;
            weightedY = 0D;
            weightedZ = 0D;
            partMassTotal = 0D;
            partMassScale = 1D;
            residualMass = 0D;
            centerX = 0D;
            centerY = 0D;
            centerZ = 0D;
            partCount = 0;
            nestedPartCount = 0;
        }

        void notePart(boolean nested) {
            ++partCount;
            if (nested) {
                ++nestedPartCount;
            }
        }

        void add(double mass, double x, double y, double z, boolean nested) {
            notePart(nested);
            if (!Double.isFinite(mass) || mass <= 0D) {
                return;
            }
            partMassTotal = saturatedAdd(partMassTotal, mass);
            double normalizedWeight;
            if (mass > maximumPartMass) {
                double rescale = maximumPartMass > 0D ? maximumPartMass / mass : 0D;
                normalizedPartMass *= rescale;
                weightedX *= rescale;
                weightedY *= rescale;
                weightedZ *= rescale;
                maximumPartMass = mass;
                normalizedWeight = 1D;
            } else {
                normalizedWeight = mass / maximumPartMass;
            }
            normalizedPartMass += normalizedWeight;
            if (Double.isFinite(x)) {
                weightedX += normalizedWeight * x;
            }
            if (Double.isFinite(y)) {
                weightedY += normalizedWeight * y;
            }
            if (Double.isFinite(z)) {
                weightedZ += normalizedWeight * z;
            }
        }

        void finish(double vehicleMass) {
            if (!Double.isFinite(vehicleMass) || vehicleMass <= 0D || maximumPartMass <= 0D || normalizedPartMass <= 0D) {
                partMassScale = 0D;
                residualMass = Double.isFinite(vehicleMass) && vehicleMass > 0D ? vehicleMass : 0D;
                return;
            }
            boolean exceedsVehicleMass = maximumPartMass > vehicleMass / normalizedPartMass;
            double accountedPartMass = exceedsVehicleMass ? vehicleMass : maximumPartMass * normalizedPartMass;
            partMassScale = exceedsVehicleMass ? (vehicleMass / maximumPartMass) / normalizedPartMass : 1D;
            residualMass = Math.max(0D, vehicleMass - accountedPartMass);
            double partMassFraction = accountedPartMass / vehicleMass;
            centerX = normalizedPartMass > 0D && Double.isFinite(weightedX)
                    ? weightedX / normalizedPartMass * partMassFraction : 0D;
            centerY = normalizedPartMass > 0D && Double.isFinite(weightedY)
                    ? weightedY / normalizedPartMass * partMassFraction : 0D;
            centerZ = normalizedPartMass > 0D && Double.isFinite(weightedZ)
                    ? weightedZ / normalizedPartMass * partMassFraction : 0D;
        }
    }

    static final class Result {
        final double yawDeltaDegrees;
        final boolean slipping;

        Result(double yawDeltaDegrees, boolean slipping) {
            this.yawDeltaDegrees = yawDeltaDegrees;
            this.slipping = slipping;
        }
    }
}
