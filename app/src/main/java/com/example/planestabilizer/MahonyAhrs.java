package com.example.planestabilizer;

/**
 * Mahony 互补滤波：陀螺积分 + 加速度重力校正。
 * 四元数 q 表示「机体系 -> 世界系(F)」，F 为 z 轴朝上的常平架系（无磁力计，偏航角不观测，由陀螺积分）。
 */
public class MahonyAhrs {

    public static final float KP = 1.6f;
    public static final float KI = 0.02f;

    /** q = [w, x, y, z]，机体系 -> F */
    public final float[] q = new float[]{1f, 0f, 0f, 0f};
    private final float[] iErr = new float[3];
    private final float[] gb = new float[3];

    public void setGyroBias(float bx, float by, float bz) {
        gb[0] = bx;
        gb[1] = by;
        gb[2] = bz;
    }

    public void reset(float[] qInit) {
        q[0] = qInit[0];
        q[1] = qInit[1];
        q[2] = qInit[2];
        q[3] = qInit[3];
        iErr[0] = iErr[1] = iErr[2] = 0f;
    }

    /**
     * @param isStatic 判定为静止：冻结角速度积分（杜绝静态偏航漂移），同时让零偏跟踪当前陀螺均值
     *                 （零偏随温度慢漂，起步标定一次不够），仅保留加速度重力校正来维持水平。
     */
    public void update(float gx, float gy, float gz, float ax, float ay, float az, float dt, boolean isStatic) {
        if (dt <= 0f || dt > 0.1f) dt = 0.02f;
        if (isStatic) {
            // 静止：慢速学习零偏，本次不积分转动
            float k = Math.min(1f, dt / 0.6f);
            gb[0] += (gx - gb[0]) * k;
            gb[1] += (gy - gb[1]) * k;
            gb[2] += (gz - gb[2]) * k;
            gx = 0f;
            gy = 0f;
            gz = 0f;
        } else {
            gx -= gb[0];
            gy -= gb[1];
            gz -= gb[2];
        }

        float amag = (float) Math.sqrt(ax * ax + ay * ay + az * az);
        if (amag > 1f) {
            float w = 1f;
            if (Math.abs(amag - 9.80665f) > 1.2f) w = 0.12f; // 有明显线加速度时降低重力权重
            float in = 1f / amag;
            float anx = ax * in, any = ay * in, anz = az * in;

            float q0 = q[0], q1 = q[1], q2 = q[2], q3 = q[3];
            float vx = 2f * (q1 * q3 - q0 * q2);
            float vy = 2f * (q0 * q1 + q2 * q3);
            float vz = q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3;

            float ex = any * vz - anz * vy;
            float ey = anz * vx - anx * vz;
            float ez = anx * vy - any * vx;

            if (KI > 0f) {
                iErr[0] += KI * ex * dt * w;
                iErr[1] += KI * ey * dt * w;
                iErr[2] += KI * ez * dt * w;
                gx += iErr[0];
                gy += iErr[1];
                gz += iErr[2];
            }
            gx += KP * ex * w;
            gy += KP * ey * w;
            gz += KP * ez * w;
        }

        float q0 = q[0], q1 = q[1], q2 = q[2], q3 = q[3];
        float h = 0.5f * dt;
        float n0 = q0 + (-q1 * gx - q2 * gy - q3 * gz) * h;
        float n1 = q1 + (q0 * gx + q2 * gz - q3 * gy) * h;
        float n2 = q2 + (q0 * gy - q1 * gz + q3 * gx) * h;
        float n3 = q3 + (q0 * gz + q1 * gy - q2 * gx) * h;
        float nn = (float) Math.sqrt(n0 * n0 + n1 * n1 + n2 * n2 + n3 * n3);
        if (nn > 1e-6f) {
            q[0] = n0 / nn;
            q[1] = n1 / nn;
            q[2] = n2 / nn;
            q[3] = n3 / nn;
        }
    }

    /** 绕 F 系 z 轴施加一个偏航修正：q <- qz(rad) * q */
    public void applyYawOffset(float rad) {
        float h = rad * 0.5f;
        float c = (float) Math.cos(h), s = (float) Math.sin(h);
        float q0 = q[0], q1 = q[1], q2 = q[2], q3 = q[3];
        float n0 = c * q0 - s * q3;
        float n1 = c * q1 - s * q2;
        float n2 = c * q2 + s * q1;
        float n3 = c * q3 + s * q0;
        float nn = (float) Math.sqrt(n0 * n0 + n1 * n1 + n2 * n2 + n3 * n3);
        if (nn > 1e-6f) {
            q[0] = n0 / nn;
            q[1] = n1 / nn;
            q[2] = n2 / nn;
            q[3] = n3 / nn;
        }
    }

    /** 四元数 -> 3x3 旋转矩阵（行优先，机体系 -> F） */
    public static float[] quatToMat3(float[] q) {
        float w = q[0], x = q[1], y = q[2], z = q[3];
        float xx = x * x, yy = y * y, zz = z * z;
        float xy = x * y, xz = x * z, yz = y * z;
        float wx = w * x, wy = w * y, wz = w * z;
        return new float[]{
                1f - 2f * (yy + zz), 2f * (xy - wz), 2f * (xz + wy),
                2f * (xy + wz), 1f - 2f * (xx + zz), 2f * (yz - wx),
                2f * (xz - wy), 2f * (yz + wx), 1f - 2f * (xx + yy)
        };
    }

    /** 欧拉角：roll, pitch, yaw（度），z-y-x 顺序 */
    public static float[] eulerDeg(float[] r) {
        float pitch = (float) Math.toDegrees(Math.asin(Math.max(-1f, Math.min(1f, -r[6]))));
        float roll = (float) Math.toDegrees(Math.atan2(r[7], r[8]));
        float yaw = (float) Math.toDegrees(Math.atan2(r[3], r[0]));
        return new float[]{roll, pitch, yaw};
    }

    /** 把单位向量 from 转到 to 的最短弧四元数 */
    public static float[] shortestArc(float[] from, float[] to) {
        float d = from[0] * to[0] + from[1] * to[1] + from[2] * to[2];
        if (d > 0.999999f) return new float[]{1f, 0f, 0f, 0f};
        if (d < -0.999999f) {
            float ax = 1f, ay = 0f, az = 0f;
            if (Math.abs(from[0]) > 0.9f) { ax = 0f; ay = 1f; az = 0f; }
            // 轴需垂直于 from
            float px = from[1] * az - from[2] * ay;
            float py = from[2] * ax - from[0] * az;
            float pz = from[0] * ay - from[1] * ax;
            float l = (float) Math.sqrt(px * px + py * py + pz * pz);
            if (l < 1e-6f) return new float[]{1f, 0f, 0f, 0f};
            return new float[]{0f, px / l, py / l, pz / l};
        }
        float cx = from[1] * to[2] - from[2] * to[1];
        float cy = from[2] * to[0] - from[0] * to[2];
        float cz = from[0] * to[1] - from[1] * to[0];
        float w = 1f + d;
        float l = (float) Math.sqrt(w * w + cx * cx + cy * cy + cz * cz);
        return new float[]{w / l, cx / l, cy / l, cz / l};
    }
}
