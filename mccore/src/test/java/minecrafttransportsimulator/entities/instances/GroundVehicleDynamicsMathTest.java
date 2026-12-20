package minecrafttransportsimulator.entities.instances;

public final class GroundVehicleDynamicsMathTest {
    private static final double EPSILON = 1.0E-6D;

    private GroundVehicleDynamicsMathTest() {
    }

    public static void main(String[] args) {
        testMassAccounting();
        testStaticAxleLoads();
        testContactLossLoads();
        testLongitudinalTransfer();
        testLateralTransfer();
        testReverseSteeringSigns();
        testCombinedGrip();
        testForceRecovery();
        System.out.println("GroundVehicleDynamicsMathTest passed");
    }

    private static void testMassAccounting() {
        GroundVehicleDynamics.MassAccumulator accumulator = new GroundVehicleDynamics.MassAccumulator();
        double chassisMass = 500D;
        double assemblyMass = 160D;
        double engineSubtreeMass = 150D;
        double engineCoreMass = 10D;
        double assemblyOwnMass = GroundVehicleDynamics.calculateOwnPartMass(assemblyMass, engineSubtreeMass);
        double engineOwnMass = GroundVehicleDynamics.calculateOwnPartMass(engineSubtreeMass, engineCoreMass);
        double coreOwnMass = GroundVehicleDynamics.calculateOwnPartMass(engineCoreMass, 0D);
        checkClose(10D, assemblyOwnMass, "assembly own mass");
        checkClose(140D, engineOwnMass, "nested engine own mass");
        checkClose(10D, coreOwnMass, "deep child own mass");
        checkClose(0D, GroundVehicleDynamics.calculateOwnPartMass(20D, 30D), "invalid negative own mass");

        accumulator.add(chassisMass, 0D, 0D, 0D, false);
        accumulator.add(assemblyOwnMass, 0D, 0D, 1D, true);
        accumulator.add(engineOwnMass, 0D, 0D, 2D, true);
        accumulator.add(coreOwnMass, 0D, 0D, 3D, true);
        accumulator.finish(660D);
        checkClose(660D, accumulator.partMassTotal * accumulator.partMassScale + accumulator.residualMass,
                "mass conservation");
        checkClose(320D / 660D, accumulator.centerZ, "nested mass COM");
        checkClose(4D, accumulator.partCount, "part count");
        checkClose(3D, accumulator.nestedPartCount, "nested part count");

        GroundVehicleDynamics.MassAccumulator withoutEngine = new GroundVehicleDynamics.MassAccumulator();
        withoutEngine.add(chassisMass, 0D, 0D, 0D, false);
        withoutEngine.add(assemblyOwnMass, 0D, 0D, 1D, true);
        withoutEngine.finish(510D);
        checkTrue(accumulator.centerZ > withoutEngine.centerZ, "adding nested engine moves COM");
        checkClose(510D, withoutEngine.partMassTotal, "removed nested subtree is not retained");

        GroundVehicleDynamics.MassAccumulator scaled = new GroundVehicleDynamics.MassAccumulator();
        scaled.add(200D, 0D, 0D, 1D, false);
        scaled.finish(100D);
        checkClose(100D, scaled.partMassTotal * scaled.partMassScale + scaled.residualMass,
                "part mass capped to vehicle mass");
    }

    private static void testStaticAxleLoads() {
        double[] loads = new double[GroundVehicleDynamics.LOAD_RESULT_SIZE];
        GroundVehicleDynamics.calculateNormalLoads(1000D, 0D, -2D, 2D, 2D, 0D, 0D, 0.5D, 1D,
                true, true, true, true, loads);
        checkClose(4905D, loads[GroundVehicleDynamics.LOAD_STATIC_FRONT], "symmetric front axle");
        checkClose(4905D, loads[GroundVehicleDynamics.LOAD_STATIC_REAR], "symmetric rear axle");
        checkClose(2452.5D, loads[GroundVehicleDynamics.LOAD_FRONT_LEFT], "symmetric wheel load");
        checkClose(9810D, loads[GroundVehicleDynamics.LOAD_SUM], "symmetric total load");

        GroundVehicleDynamics.calculateNormalLoads(1000D, 1D, -2D, 2D, 2D, 0D, 0D, 0.5D, 1D,
                true, true, true, true, loads);
        checkClose(7357.5D, loads[GroundVehicleDynamics.LOAD_STATIC_FRONT], "forward COM");
        GroundVehicleDynamics.calculateNormalLoads(1000D, -1D, -2D, 2D, 2D, 0D, 0D, 0.5D, 1D,
                true, true, true, true, loads);
        checkClose(2452.5D, loads[GroundVehicleDynamics.LOAD_STATIC_FRONT], "rearward COM");
    }

    private static void testContactLossLoads() {
        double[] loads = new double[GroundVehicleDynamics.LOAD_RESULT_SIZE];
        boolean[][] cases = new boolean[][] {
                {true, true, true, false},
                {true, true, false, false},
                {true, false, true, false},
                {true, false, false, false},
                {false, false, false, false}
        };
        for (boolean[] contacts : cases) {
            GroundVehicleDynamics.calculateNormalLoads(1000D, 0D, -2D, 2D, 2D, 0D, 0D, 0.5D, 1D,
                    contacts[0], contacts[1], contacts[2], contacts[3], loads);
            int count = 0;
            double sum = 0D;
            for (int index = 0; index < 4; ++index) {
                double load = loads[index];
                checkTrue(Double.isFinite(load) && load >= 0D, "contact load is finite and nonnegative");
                sum += load;
                if (contacts[index]) {
                    ++count;
                }
            }
            checkClose(count == 0 ? 0D : 9810D, sum, "contact loss preserves supported weight");
            checkClose(count, loads[GroundVehicleDynamics.LOAD_CONTACT_COUNT], "contact count");
        }

        GroundVehicleDynamics.calculateNormalLoads(1000D, 0D, -2D, 2D, 2D, 0D, 0D, 0.5D, 1D,
                true, true, false, false, loads);
        checkClose(9810D, loads[GroundVehicleDynamics.LOAD_STATIC_FRONT], "lost rear axle takes vehicle weight");
        checkClose(0D, loads[GroundVehicleDynamics.LOAD_STATIC_REAR], "lost rear axle has no load");

        GroundVehicleDynamics.calculateNormalLoads(0D, 0D, -2D, 2D, 2D, 0D, 0D, 0.5D, 1D,
                true, true, true, true, loads);
        checkClose(0D, loads[GroundVehicleDynamics.LOAD_SUM], "zero mass creates no normal load");
    }

    private static void testLongitudinalTransfer() {
        double[] loads = new double[GroundVehicleDynamics.LOAD_RESULT_SIZE];
        GroundVehicleDynamics.calculateNormalLoads(1000D, 0D, -2D, 2D, 2D, 2D, 0D, 0.5D, 1D,
                true, true, true, true, loads);
        checkClose(250D, loads[GroundVehicleDynamics.LOAD_LONGITUDINAL_TRANSFER], "acceleration transfer magnitude");
        checkClose(4655D, loads[GroundVehicleDynamics.LOAD_DYNAMIC_FRONT], "acceleration unloads front");
        checkClose(5155D, loads[GroundVehicleDynamics.LOAD_DYNAMIC_REAR], "acceleration loads rear");
        checkClose(9810D, loads[GroundVehicleDynamics.LOAD_SUM], "acceleration conserves weight");

        GroundVehicleDynamics.calculateNormalLoads(1000D, 0D, -2D, 2D, 2D, -2D, 0D, 0.5D, 1D,
                true, true, true, true, loads);
        checkClose(-250D, loads[GroundVehicleDynamics.LOAD_LONGITUDINAL_TRANSFER], "braking transfer sign");
        checkClose(5155D, loads[GroundVehicleDynamics.LOAD_DYNAMIC_FRONT], "braking loads front");
        checkClose(4655D, loads[GroundVehicleDynamics.LOAD_DYNAMIC_REAR], "braking unloads rear");

        GroundVehicleDynamics.calculateNormalLoads(1000D, 0D, -2D, 2D, 2D, Double.MAX_VALUE,
                -Double.MAX_VALUE, 10D, 3D, true, true, true, true, loads);
        checkClose(9810D, loads[GroundVehicleDynamics.LOAD_SUM], "extreme acceleration remains normalized");
        for (int index = 0; index < 4; ++index) {
            checkTrue(Double.isFinite(loads[index]) && loads[index] >= 0D, "extreme transfer remains finite and nonnegative");
        }

        GroundVehicleDynamics.calculateNormalLoads(1000D, 0D, -2D, 2D, 2D, Double.NaN,
                Double.NaN, 0.5D, Double.NaN, true, true, true, true, loads);
        checkClose(9810D, loads[GroundVehicleDynamics.LOAD_SUM], "invalid acceleration does not poison loads");
    }

    private static void testLateralTransfer() {
        double[] loads = new double[GroundVehicleDynamics.LOAD_RESULT_SIZE];
        GroundVehicleDynamics.calculateNormalLoads(1000D, 0D, -2D, 2D, 2D, 0D, 2D, 0.5D, 1D,
                true, true, true, true, loads);
        checkClose(125D, loads[GroundVehicleDynamics.LOAD_LATERAL_FRONT_TRANSFER], "left-turn transfer");
        checkClose(2327.5D, loads[GroundVehicleDynamics.LOAD_FRONT_LEFT], "inside-side load decreases");
        checkClose(2577.5D, loads[GroundVehicleDynamics.LOAD_FRONT_RIGHT], "outside-side load increases");
        checkClose(9810D, loads[GroundVehicleDynamics.LOAD_SUM], "lateral transfer conserves weight");

        GroundVehicleDynamics.calculateNormalLoads(1000D, 0D, -2D, 2D, 2D, 0D, -2D, 0.5D, 1D,
                true, true, true, true, loads);
        checkClose(2577.5D, loads[GroundVehicleDynamics.LOAD_FRONT_LEFT], "opposite turn loads opposite side");
    }

    private static void testReverseSteeringSigns() {
        checkTrue(yawMoment(10D, 0.2D) > 0D, "forward left steering yaw");
        checkTrue(yawMoment(10D, -0.2D) < 0D, "forward right steering yaw");
        checkTrue(yawMoment(-10D, 0.2D) < 0D, "reverse left steering yaw");
        checkTrue(yawMoment(-10D, -0.2D) > 0D, "reverse right steering yaw");
    }

    private static double yawMoment(double longitudinalSpeed, double steerAngle) {
        double wheelSin = Math.sin(steerAngle);
        double wheelCos = Math.cos(steerAngle);
        double wheelLongitudinalSpeed = longitudinalSpeed * wheelCos;
        double wheelLateralSpeed = -longitudinalSpeed * wheelSin;
        double direction = wheelLongitudinalSpeed < 0D ? -1D : 1D;
        double slipAngle = GroundVehicleDynamics.calculateSlipAngle(
                wheelLongitudinalSpeed, wheelLateralSpeed, direction);
        double lateralForce = GroundVehicleDynamics.calculateLateralTargetForce(100D, 4D, slipAngle, direction);
        return 2D * lateralForce * wheelCos;
    }

    private static void testCombinedGrip() {
        double fullLongitudinalUse = 1D;
        checkClose(0D, GroundVehicleDynamics.calculateLateralCapacity(100D, fullLongitudinalUse),
                "full longitudinal use leaves no lateral capacity");
        double longitudinalUse = 0.6D;
        double lateralCapacity = GroundVehicleDynamics.calculateLateralCapacity(100D, longitudinalUse);
        double lateralForce = lateralCapacity;
        double lateralUse = lateralForce / 100D;
        double combinedUse = GroundVehicleDynamics.calculateCombinedUse(longitudinalUse, lateralUse);
        checkClose(1D, combinedUse, "combined tire use reaches friction ellipse boundary");
        checkClose(1D, GroundVehicleDynamics.calculateCombinedUse(1D, 0D), "full grip saturation");
    }

    private static void testForceRecovery() {
        double initialContactForce = GroundVehicleDynamics.smoothLateralForce(0D, false, 100D, 100D, 0.65D, 0.9D);
        checkClose(20D, initialContactForce, "recontact force starts smoothly");
        double releasedForce = GroundVehicleDynamics.smoothLateralForce(80D, true, 0D, 100D, 0.65D, 0.9D);
        checkClose(8D, releasedForce, "lateral force decays after slip");
        checkClose(0D, GroundVehicleDynamics.smoothLateralForce(80D, true, 0D, 0D, 0.65D, 0.9D),
                "zero contact capacity clears tire force");
    }

    private static void checkClose(double expected, double actual, String label) {
        if (!Double.isFinite(actual) || Math.abs(expected - actual) > EPSILON) {
            throw new AssertionError(label + ": expected " + expected + ", got " + actual);
        }
    }

    private static void checkTrue(boolean condition, String label) {
        if (!condition) {
            throw new AssertionError(label);
        }
    }
}
