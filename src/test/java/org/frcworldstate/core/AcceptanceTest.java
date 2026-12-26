package org.frcworldstate.core;

public final class AcceptanceTest {
    private AcceptanceTest() {}
    public static void main(String[] args) throws Exception {
        TrackerWorkerTest.run();
        MotionReadoutTest.run();
        EnvelopeTest.run();
        PickupSafetyTest.run();
        PickupBindingsTest.run();
        TargetSelectorTest.run();
        ShadowDecisionCoordinatorTest.run();
        PredictionContractTest.main(new String[0]);
        // Planner contract version 2
        MotionContractTest.run();
        SweepTest.run();
        PlanValidationV2Test.run();
        MotionSafetyTest.run();
        StaleTracksTest.run();
        TrajectoryIntentTest.run();
        System.out.println("All pure-Java acceptance suites passed (CPU synthetic; no hardware evidence).");
    }
}
