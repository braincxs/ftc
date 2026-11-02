package org.firstinspires.ftc.teamcode.robusta.subsystem;

import com.acmerobotics.dashboard.config.Config;

@Config
public final class ShooterTable {
    public static double MIN_DISTANCE = 60.0;
    public static double MAX_DISTANCE = 175.0;

    // { Distance (in), RPM, Hood Position }
    private static final double[][] RAW_TABLE = {


            {  30.00, 2200.0, 0.100 },
            {  55.37, 2460.0, 0.250 },
            {  75.37, 2600.0, 0.350 },
            {  90.37, 2810.0, 0.350 },
            { 106.56, 3000.0, 0.450 },
            // ---> BOOSTED VALUES FOR >= 115 INCHES <---
            { 115.00, 3100.0, 0.550 },
            { 118.00, 3250.0, 0.590 },
            { 129.96, 3650.0, 0.710 },
            { 142.60, 3500.0, 0.710 },
            { 152.00, 3600.0, 0.700 },
            { 175.00, 3650.0, 0.710 },
    };

    private static final int N = RAW_TABLE.length;
    private static final double[] DISTANCES  = new double[N];
    private static final double[] RPMS       = new double[N];
    private static final double[] HOODS      = new double[N];
    private static final double[] RPM_SLOPES = new double[N - 1];
    private static final double[] HOOD_SLOPES= new double[N - 1];

    static {
        for (int i = 0; i < N; i++) {
            DISTANCES[i] = RAW_TABLE[i][0];
            RPMS[i]      = RAW_TABLE[i][1];
            HOODS[i]     = RAW_TABLE[i][2];
        }
        for (int i = 0; i < N - 1; i++) {
            double dx = DISTANCES[i + 1] - DISTANCES[i];
            RPM_SLOPES[i] = (RPMS[i + 1]  - RPMS[i])  / dx;
            HOOD_SLOPES[i]= (HOODS[i + 1] - HOODS[i]) / dx;
        }
    }

    public static final class ShooterParams {
        public double rpm;
        public double hood;
    }

    private static final ShooterParams RESULT = new ShooterParams();

    public static ShooterParams lookup(double distance) {
        if (distance <= DISTANCES[0]) {
            RESULT.rpm = RPMS[0]; RESULT.hood = HOODS[0]; return RESULT;
        }
        if (distance >= DISTANCES[N - 1]) {
            RESULT.rpm = RPMS[N - 1]; RESULT.hood = HOODS[N - 1]; return RESULT;
        }

        int lo = 0;
        int hi = N - 2;
        while (lo < hi) {
            int mid = (lo + hi + 1) >>> 1;
            if (DISTANCES[mid] <= distance) lo = mid;
            else hi = mid - 1;
        }

        double dx = distance - DISTANCES[lo];
        RESULT.rpm  = RPMS[lo]  + RPM_SLOPES[lo]  * dx;
        RESULT.hood = HOODS[lo] + HOOD_SLOPES[lo] * dx;
        return RESULT;
    }
}