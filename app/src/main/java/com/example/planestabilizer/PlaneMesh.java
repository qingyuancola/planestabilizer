package com.example.planestabilizer;

/** 程序化生成三维小飞机网格（机头 +Z、机翼沿 X、上为 +Y） */
public class PlaneMesh {
    public float[] pos, nrm, col;
    public int count;

    private float[] P = new float[20000], N = new float[20000], C = new float[20000];
    private int n = 0;

    public PlaneMesh() {
        build();
        pos = new float[n * 3];
        nrm = new float[n * 3];
        col = new float[n * 3];
        System.arraycopy(P, 0, pos, 0, n * 3);
        System.arraycopy(N, 0, nrm, 0, n * 3);
        System.arraycopy(C, 0, col, 0, n * 3);
        count = n;
    }

    private static float[] v(float x, float y, float z) {
        return new float[]{x, y, z};
    }

    private static float[] sub(float[] a, float[] b) {
        return new float[]{a[0] - b[0], a[1] - b[1], a[2] - b[2]};
    }

    private static float dot(float[] a, float[] b) {
        return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
    }

    private static float[] cross(float[] a, float[] b) {
        return new float[]{
                a[1] * b[2] - a[2] * b[1],
                a[2] * b[0] - a[0] * b[2],
                a[0] * b[1] - a[1] * b[0]
        };
    }

    private void triRaw(float[] a, float[] b, float[] c, float[] color) {
        float[] u = sub(b, a), vv = sub(c, a);
        float[] nn = cross(u, vv);
        float l = (float) Math.sqrt(dot(nn, nn));
        if (l < 1e-9f) return;
        float nx = nn[0] / l, ny = nn[1] / l, nz = nn[2] / l;
        float[][] vs = {a, b, c};
        for (int i = 0; i < 3; i++) {
            int k = n * 3;
            P[k] = vs[i][0];
            P[k + 1] = vs[i][1];
            P[k + 2] = vs[i][2];
            N[k] = nx;
            N[k + 1] = ny;
            N[k + 2] = nz;
            C[k] = color[0];
            C[k + 1] = color[1];
            C[k + 2] = color[2];
            n++;
        }
    }

    /** 法向朝远离 inside 的方向 */
    private void triOut(float[] a, float[] b, float[] c, float[] color, float[] inside) {
        float[] nn = cross(sub(b, a), sub(c, a));
        float[] cen = {(a[0] + b[0] + c[0]) / 3f, (a[1] + b[1] + c[1]) / 3f, (a[2] + b[2] + c[2]) / 3f};
        if (dot(nn, sub(cen, inside)) < 0f) triRaw(a, c, b, color);
        else triRaw(a, b, c, color);
    }

    private void quadOut(float[] a, float[] b, float[] c, float[] d, float[] color, float[] inside) {
        float[] nn = cross(sub(b, a), sub(d, a));
        float[] cen = {
                (a[0] + b[0] + c[0] + d[0]) / 4f,
                (a[1] + b[1] + c[1] + d[1]) / 4f,
                (a[2] + b[2] + c[2] + d[2]) / 4f
        };
        if (dot(nn, sub(cen, inside)) < 0f) {
            triRaw(a, c, b, color);
            triRaw(a, d, c, color);
        } else {
            triRaw(a, b, c, color);
            triRaw(a, c, d, color);
        }
    }

    private static float[][] ring(float z, float r, int segs) {
        float[][] p = new float[segs][];
        for (int k = 0; k < segs; k++) {
            double a = 2.0 * Math.PI * k / segs;
            p[k] = new float[]{(float) (r * Math.cos(a)), (float) (r * Math.sin(a)), z};
        }
        return p;
    }

    private void cone(float zA, float rA, float zB, float rB, int segs, float[] color) {
        float[] inside = {0f, 0f, (zA + zB) * 0.5f};
        if (rA > 1e-4f && rB > 1e-4f) {
            float[][] A = ring(zA, rA, segs), B = ring(zB, rB, segs);
            for (int k = 0; k < segs; k++) {
                int k2 = (k + 1) % segs;
                quadOut(A[k], A[k2], B[k2], B[k], color, inside);
            }
        } else if (rA <= 1e-4f) {
            float[] apex = {0f, 0f, zA};
            float[][] B = ring(zB, rB, segs);
            for (int k = 0; k < segs; k++) {
                int k2 = (k + 1) % segs;
                triOut(apex, B[k], B[k2], color, inside);
            }
        } else {
            float[] apex = {0f, 0f, zB};
            float[][] A = ring(zA, rA, segs);
            for (int k = 0; k < segs; k++) {
                int k2 = (k + 1) % segs;
                triOut(A[k], A[k2], apex, color, inside);
            }
        }
    }

    private void hex(float[][] bot, float[][] top, float[] color) {
        float[] inside = new float[3];
        for (int i = 0; i < 4; i++) {
            inside[0] += (bot[i][0] + top[i][0]);
            inside[1] += (bot[i][1] + top[i][1]);
            inside[2] += (bot[i][2] + top[i][2]);
        }
        inside[0] /= 8f;
        inside[1] /= 8f;
        inside[2] /= 8f;
        quadOut(bot[0], bot[1], bot[2], bot[3], color, inside);
        quadOut(top[0], top[1], top[2], top[3], color, inside);
        for (int i = 0; i < 4; i++) {
            int j = (i + 1) % 4;
            quadOut(bot[i], bot[j], top[j], top[i], color, inside);
        }
    }

    /** 由 4 个平面角点 {x,y,z,thickness} 拉出厚度为 thickness 的板 */
    private void slab(float[][] c, float[] color) {
        float[][] bot = new float[4][], top = new float[4][];
        for (int i = 0; i < 4; i++) {
            bot[i] = v(c[i][0], c[i][1] - c[i][3] * 0.5f, c[i][2]);
            top[i] = v(c[i][0], c[i][1] + c[i][3] * 0.5f, c[i][2]);
        }
        hex(bot, top, color);
    }

    /** 垂直板：角点 (y,z,thicknessX) */
    private void slabYZ(float[][] c, float[] color) {
        float[][] bot = new float[4][], top = new float[4][];
        for (int i = 0; i < 4; i++) {
            bot[i] = v(-c[i][2] * 0.5f, c[i][0], c[i][1]);
            top[i] = v(c[i][2] * 0.5f, c[i][0], c[i][1]);
        }
        hex(bot, top, color);
    }

    private void build() {
        // 深色调（白底主题）：深石墨机身 + 深藏青机翼 + 砖红垂尾 / 深红机头
        float[] cBody = {0.30f, 0.35f, 0.44f};
        float[] cWing = {0.14f, 0.30f, 0.55f};
        float[] cTail = {0.20f, 0.38f, 0.62f};
        float[] cFin = {0.85f, 0.40f, 0.16f};
        float[] cSpin = {0.80f, 0.18f, 0.15f};

        // 机身：由尾到头的锥段
        float[][] rings = {
                {-1.10f, 0.00f}, {-1.04f, 0.045f}, {-0.85f, 0.085f}, {-0.45f, 0.145f},
                {0.20f, 0.175f}, {0.72f, 0.165f}, {1.00f, 0.12f}, {1.06f, 0.10f}
        };
        for (int i = 0; i < rings.length - 1; i++) {
            cone(rings[i][0], rings[i][1], rings[i + 1][0], rings[i + 1][1], 8, cBody);
        }
        // 机头整流罩
        cone(1.06f, 0.10f, 1.30f, 0.00f, 8, cSpin);

        // 主翼（左右）
        for (int s = -1; s <= 1; s += 2) {
            float sx = s;
            slab(new float[][]{
                    {0.10f * sx, 0.00f, 0.30f, 0.075f},
                    {1.52f * sx, 0.085f, 0.06f, 0.030f},
                    {1.52f * sx, 0.085f, -0.22f, 0.030f},
                    {0.10f * sx, 0.00f, -0.24f, 0.075f}
            }, cWing);
        }
        // 平尾（左右）
        for (int s = -1; s <= 1; s += 2) {
            float sx = s;
            slab(new float[][]{
                    {0.05f * sx, 0.02f, -0.74f, 0.035f},
                    {0.56f * sx, 0.05f, -0.86f, 0.022f},
                    {0.56f * sx, 0.05f, -1.04f, 0.022f},
                    {0.05f * sx, 0.02f, -1.02f, 0.035f}
            }, cTail);
        }
        // 垂尾
        slabYZ(new float[][]{
                {0.04f, -0.72f, 0.05f},
                {0.46f, -0.90f, 0.030f},
                {0.46f, -1.03f, 0.030f},
                {0.04f, -1.03f, 0.05f}
        }, cFin);
    }
}
