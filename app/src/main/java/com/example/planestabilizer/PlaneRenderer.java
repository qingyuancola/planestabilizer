package com.example.planestabilizer;

import android.opengl.GLES20;
import android.opengl.GLSurfaceView;
import android.opengl.Matrix;

import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.nio.FloatBuffer;
import java.util.Arrays;

import javax.microedition.khronos.egl.EGLConfig;
import javax.microedition.khronos.opengles.GL10;

/**
 * 姿态直显版（机尾朝观察者、机头背离镜头，飞机姿态 = 投影仪真实姿态）：
 * 主视图：透视投影，参照物（白底 + 淡灰地平线 + 极淡细网格）固定在屏幕中不动；
 *         飞机模型绕竖轴 180° 对调机头/机尾并机头上翘 6°（显出立体），
 *         姿态旋转取 S·D_W·S（S=diag(-1,1,-1)）：偏航不变、俯仰与滚转取反以匹配真实姿态。
 * 右上角：正交侧视小窗，姿态与主视图完全一致，仅改为从飞机侧面观察。
 */
public class PlaneRenderer implements GLSurfaceView.Renderer {

    private static final String VS =
            "uniform mat4 uMVP;\n" +
            "uniform mat3 uNrm;\n" +
            "uniform vec3 uLight;\n" +
            "uniform float uLit;\n" +
            "attribute vec3 aPos;\n" +
            "attribute vec3 aNormal;\n" +
            "attribute vec3 aColor;\n" +
            "varying vec3 vColor;\n" +
            "varying float vShade;\n" +
            "void main(){\n" +
            "  vec3 n = normalize(uNrm * aNormal);\n" +
            "  float d = max(dot(n, uLight), 0.0);\n" +
            "  vShade = mix(1.0, 0.50 + 0.50 * d, uLit);\n" +   // 参照物不参与光照（uLit=0），飞机用光照（uLit=1）
            "  vColor = aColor;\n" +
            "  gl_Position = uMVP * vec4(aPos, 1.0);\n" +
            "}\n";
    private static final String FS =
            "precision mediump float;\n" +
            "varying vec3 vColor;\n" +
            "varying float vShade;\n" +
            "void main(){ gl_FragColor = vec4(vColor * vShade, 1.0); }\n";
    private static final String VS2 =
            "attribute vec2 aPos;\n" +
            "void main(){ gl_Position = vec4(aPos, 0.0, 1.0); }\n";
    private static final String FS2 =
            "precision mediump float;\n" +
            "uniform vec4 uColor;\n" +
            "void main(){ gl_FragColor = uColor; }\n";

    private static final float DIST = 4.4f;       // 相机到飞机距离（模型单位）
    private static final float FOV = 42f;

    private final PlaneMesh mesh = new PlaneMesh();
    private final Geo refs = new Geo();
    private FloatBuffer posBuf, nrmBuf, colBuf;
    private FloatBuffer refPosBuf, refNrmBuf, refColBuf, gPosBuf, gNrmBuf, gColBuf;
    private int prog, prog2;
    private int aPos, aNrm, aCol, uMVP, uNrm, uLight, uLit;
    private int aPos2, uColor2;

    private final float[] mProj = new float[16], mView = new float[16], mTmp = new float[16],
            mTmp2 = new float[16], mMVP = new float[16], mModel = new float[16],
            mModelF = new float[16],
            mCamT = new float[16],
            mQ = new float[16], mQI = new float[16], mRot = new float[16],
            mProj2 = new float[16], mView2 = new float[16], mMVP2 = new float[16];
    private final float[] nrmMat = new float[9];
    private final float[] mIdent = {1f, 0f, 0f, 0f, 0f, 1f, 0f, 0f, 0f, 0f, 1f, 0f, 0f, 0f, 0f, 1f};
    private final float[] mA = new float[16], mViewRef = new float[16], mVPR = new float[16];
    /** 参照世界尺寸：地面高度、墙半宽、墙顶 */
    private static final float REF_FLOOR = -1.15f;
    private static final float REF_HALF = 6.0f;
    private static final float REF_TOP = 2.85f;

    private int w = 1, h = 1;

    /** 当前姿态四元数（机体系 -> F），由主线程/sensor 线程写入快照 */
    public volatile float[] q = {1f, 0f, 0f, 0f};
    /** 校准时刻四元数（机体系@t0 -> F） */
    private volatile float[] qInit = {1f, 0f, 0f, 0f};
    /** 校准时刻重力“向上”方向在机体系中的单位向量 */
    private volatile float[] upBody = {0f, 0f, -1f};
    /** 投影镜头方向 = flipSign * X_body（+1/-1，可一键翻转） */
    public volatile int flipSign = 1;
    private volatile boolean needModel = true;
    /** 0 = 世界固定俯视，1 = 设备相对俯视 */
    public volatile int insetMode = 0;
    /** 设备相对世界基准的偏航角（度），用于设备相对俯视小窗 */
    public volatile float yawRelDeg = 0f;

    private volatile int insetX = 0, insetY = 0, insetSize = 0;

    /** 主视图固定视角：仅绕 X 轴 -6° 的俯仰偏置（左右无偏置，完全居中对称） */
    private final float[] mOff = new float[16];
    /** 机头/机尾对调：绕世界竖轴 180°（diag(-1,1,-1)） */
    private final float[] mFlip = {
            -1f, 0f, 0f, 0f,
            0f, 1f, 0f, 0f,
            0f, 0f, -1f, 0f,
            0f, 0f, 0f, 1f
    };
    /** mBase = mOff · mFlip（机尾朝观察者，机头上翘 6°） */
    private final float[] mBase = new float[16];
    /** mPlane = A · mBase：飞机纯姿态旋转（不含平移，主/侧视共用） */
    private final float[] mPlane = new float[16];

    private float[] cachedQInit, cachedUp;
    private int cachedFlip = 0;

    public void setCalibrated(float[] qInitArr, float[] upArr) {
        qInit = new float[]{qInitArr[0], qInitArr[1], qInitArr[2], qInitArr[3]};
        upBody = new float[]{upArr[0], upArr[1], upArr[2]};
        needModel = true;
    }

    public void setAttitude(float[] qq) {
        q = qq;
    }

    /** x 为距左像素、y 为距顶像素、size 为边长像素 */
    public void setInsetRect(int x, int yFromTop, int size) {
        insetX = x;
        insetY = yFromTop;
        insetSize = size;
    }

    /**
     * 镜头前向在机体系中的单位向量：取 ±X_body 投影到水平面（垂直于重力）。
     * 本机实测：Z_body 为竖直轴（yaw 绕 Z），Y_body 为俯仰轴，故镜头沿 X_body。
     */
    public static float[] lensForward(float[] upArr, int flip) {
        float ux = upArr[0], uy = upArr[1], uz = upArr[2];
        float ul = (float) Math.sqrt(ux * ux + uy * uy + uz * uz);
        if (ul < 1e-4f) {
            ux = 0f;
            uy = 0f;
            uz = -1f;
            ul = 1f;
        }
        ux /= ul;
        uy /= ul;
        uz /= ul;
        float s = flip >= 0 ? 1f : -1f;
        float fx = s, fy = 0f, fz = 0f;
        float d = fx * ux;
        fx -= d * ux;
        fy -= d * uy;
        fz -= d * uz;
        float fl = (float) Math.sqrt(fx * fx + fy * fy + fz * fz);
        if (fl < 0.25f) {
            // 退化保护：改用 Y_body 投影
            fx = 0f;
            fy = 1f;
            fz = 0f;
            d = fy * uy;
            fx -= d * ux;
            fy -= d * uy;
            fz -= d * uz;
            fl = (float) Math.sqrt(fx * fx + fy * fy + fz * fz);
        }
        if (fl < 1e-4f) return new float[]{1f, 0f, 0f};
        return new float[]{fx / fl, fy / fl, fz / fl};
    }

    @Override
    public void onSurfaceCreated(GL10 gl, EGLConfig config) {
        prog = link(VS, FS);
        aPos = GLES20.glGetAttribLocation(prog, "aPos");
        aNrm = GLES20.glGetAttribLocation(prog, "aNormal");
        aCol = GLES20.glGetAttribLocation(prog, "aColor");
        uMVP = GLES20.glGetUniformLocation(prog, "uMVP");
        uNrm = GLES20.glGetUniformLocation(prog, "uNrm");
        uLight = GLES20.glGetUniformLocation(prog, "uLight");
        uLit = GLES20.glGetUniformLocation(prog, "uLit");

        prog2 = link(VS2, FS2);
        aPos2 = GLES20.glGetAttribLocation(prog2, "aPos");
        uColor2 = GLES20.glGetUniformLocation(prog2, "uColor");

        posBuf = buf(mesh.pos);
        nrmBuf = buf(mesh.nrm);
        colBuf = buf(mesh.col);
        buildRefs();

        // 机头上翘 6°（机尾朝观察者时机头略抬高，显出立体）
        // 左右偏置（原绕 Y 轴 16°）已去掉，保证左右完全居中对称
        Matrix.setRotateM(mOff, 0, 6f, 1f, 0f, 0f);
        Matrix.multiplyMM(mBase, 0, mOff, 0, mFlip, 0);

        cachedQInit = null;
        cachedUp = null;
        cachedFlip = 0;
        needModel = true;

        GLES20.glEnable(GLES20.GL_DEPTH_TEST);
        GLES20.glDisable(GLES20.GL_CULL_FACE);
    }

    @Override
    public void onSurfaceChanged(GL10 gl, int width, int height) {
        w = Math.max(1, width);
        h = Math.max(1, height);
    }

    @Override
    public void onDrawFrame(GL10 gl) {
        float[] qs = q;
        float[] qi = qInit;
        float[] up = upBody;
        int fl = flipSign;
        if (needModel || qi != cachedQInit || up != cachedUp || fl != cachedFlip) {
            buildModel(qi, up, fl);
            cachedQInit = qi;
            cachedUp = up;
            cachedFlip = fl;
            needModel = false;
        }

        quatMat4(qs, mQ);
        quatMat4(qi, mQI);
        Matrix.perspectiveM(mProj, 0, FOV, (float) w / (float) h, 0.1f, 80f);

        // 固定相机：参照物在屏幕中始终不动；仅带 -6° 俯仰偏置，左右无偏置
        System.arraycopy(mOff, 0, mView, 0, 16);
        mView[12] = 0f;
        mView[13] = 0f;
        mView[14] = -DIST;
        mView[15] = 1f;
        Matrix.multiplyMM(mVPR, 0, mProj, 0, mView, 0);

        // 姿态直显：参照物固定屏幕，飞机姿态反映投影仪真实姿态
        //   D   = R_init^T · R(t)          设备相对校准时刻的旋转（b0 系）
        //   D_W = C^T · D · C              同一旋转在 W 系中的表达
        //   A   = S · D_W · S  (S=diag(-1,1,-1))  偏航不变、俯仰/滚转取反
        //   M_plane = A · mBase            mBase=机头/机尾对调 + 机头上翘 6°
        Matrix.transposeM(mTmp, 0, mQI, 0);             // R_init^T
        Matrix.multiplyMM(mRot, 0, mTmp, 0, mQ, 0);     // D
        Matrix.multiplyMM(mTmp2, 0, mRot, 0, mModel, 0);// D · C
        Matrix.multiplyMM(mA, 0, mCamT, 0, mTmp2, 0);   // D_W = C^T · D · C
        Matrix.multiplyMM(mTmp2, 0, mFlip, 0, mA, 0);   // S · D_W
        Matrix.multiplyMM(mA, 0, mTmp2, 0, mFlip, 0);   // S · D_W · S
        Matrix.multiplyMM(mPlane, 0, mA, 0, mBase, 0);  // A · mBase（纯旋转）
        System.arraycopy(mPlane, 0, mTmp, 0, 16);
        mTmp[12] = 0f;
        mTmp[13] = 0f;
        mTmp[14] = -DIST;
        mTmp[15] = 1f;
        Matrix.multiplyMM(mMVP, 0, mProj, 0, mTmp, 0);

        GLES20.glViewport(0, 0, w, h);
        GLES20.glDisable(GLES20.GL_SCISSOR_TEST);
        GLES20.glClearColor(1f, 1f, 1f, 1f);   // 白色背景（浅色主题）
        GLES20.glClear(GLES20.GL_COLOR_BUFFER_BIT | GLES20.GL_DEPTH_BUFFER_BIT);
        drawGeo(mVPR, gPosBuf, gNrmBuf, gColBuf, refs.groundN);
        drawGeo(mVPR, refPosBuf, refNrmBuf, refColBuf, refs.n);
        drawMesh(mMVP, mPlane);

        int s = insetSize;
        if (s > 0) {
            int gx = insetX;
            int gy = h - insetY - s;
            if (gx >= 0 && gy >= 0 && gx + s <= w && gy + s <= h) {
                GLES20.glEnable(GLES20.GL_SCISSOR_TEST);
                GLES20.glScissor(gx, gy, s, s);
                GLES20.glClearColor(0.972f, 0.980f, 0.990f, 1f);   // 侧视小窗浅灰白底
                GLES20.glClear(GLES20.GL_COLOR_BUFFER_BIT | GLES20.GL_DEPTH_BUFFER_BIT);
                GLES20.glDisable(GLES20.GL_SCISSOR_TEST);

                GLES20.glViewport(gx, gy, s, s);

                // 侧视相机：从 +X 侧看飞机（机头朝右），与主视图完全相同的姿态矩阵 mTmp
                Matrix.setLookAtM(mView2, 0, 5.0f, 0.45f, 0.30f, 0f, 0f, 0f, 0f, 1f, 0f);
                Matrix.orthoM(mProj2, 0, -1.75f, 1.75f, -1.75f, 1.75f, 0.1f, 20f);
                Matrix.multiplyMM(mTmp2, 0, mProj2, 0, mView2, 0);
                Matrix.multiplyMM(mMVP2, 0, mTmp2, 0, mPlane, 0);
                drawMesh(mMVP2, mPlane);

                drawInsetDecor(s);
            }
        }
    }

    private void drawInsetDecor(int sPx) {
        GLES20.glDisable(GLES20.GL_DEPTH_TEST);
        GLES20.glUseProgram(prog2);
        GLES20.glEnableVertexAttribArray(aPos2);

        float t = 4f / (float) sPx; // 约 2px 边框（NDC 全宽为 2）
        float[] border = new float[]{
                -1f, 1f - t, 1f, 1f, -1f, 1f, 1f, 1f - t, 1f, 1f, -1f, 1f - t,
                -1f, -1f, 1f, -1f + t, -1f, -1f + t, 1f, -1f, 1f, -1f + t, -1f, -1f,
                -1f, -1f, -1f + t, 1f, -1f, -1f, -1f + t, 1f, -1f + t, -1f, -1f, 1f,
                1f - t, -1f, 1f, 1f, 1f - t, -1f, 1f, 1f, 1f - t, 1f, 1f - t, 1f
        };
        draw2D(border, 0.20f, 0.28f, 0.40f, 1f);

        GLES20.glDisableVertexAttribArray(aPos2);
        GLES20.glEnable(GLES20.GL_DEPTH_TEST);
    }

    private void draw2D(float[] data, float r, float g, float b, float a) {
        FloatBuffer fb = ByteBuffer.allocateDirect(data.length * 4).order(ByteOrder.nativeOrder()).asFloatBuffer();
        fb.put(data).position(0);
        GLES20.glUniform4f(uColor2, r, g, b, a);
        GLES20.glVertexAttribPointer(aPos2, 2, GLES20.GL_FLOAT, false, 0, fb);
        GLES20.glDrawArrays(GLES20.GL_TRIANGLES, 0, data.length / 2);
    }

    private void drawMesh(float[] mvp, float[] model) {
        GLES20.glUseProgram(prog);
        nrmMat[0] = model[0];
        nrmMat[1] = model[1];
        nrmMat[2] = model[2];
        nrmMat[3] = model[4];
        nrmMat[4] = model[5];
        nrmMat[5] = model[6];
        nrmMat[6] = model[8];
        nrmMat[7] = model[9];
        nrmMat[8] = model[10];
        GLES20.glUniformMatrix3fv(uNrm, 1, false, nrmMat, 0);
        GLES20.glUniformMatrix4fv(uMVP, 1, false, mvp, 0);
        GLES20.glUniform3f(uLight, 0.36f, 0.50f, 0.79f);
        GLES20.glUniform1f(uLit, 1f);

        GLES20.glVertexAttribPointer(aPos, 3, GLES20.GL_FLOAT, false, 0, posBuf);
        GLES20.glEnableVertexAttribArray(aPos);
        GLES20.glVertexAttribPointer(aNrm, 3, GLES20.GL_FLOAT, false, 0, nrmBuf);
        GLES20.glEnableVertexAttribArray(aNrm);
        GLES20.glVertexAttribPointer(aCol, 3, GLES20.GL_FLOAT, false, 0, colBuf);
        GLES20.glEnableVertexAttribArray(aCol);
        GLES20.glDrawArrays(GLES20.GL_TRIANGLES, 0, mesh.count);
    }

    /**
     * 由校准时刻姿态建立 C：列向量依次为 右翼 r、上 u、机头 f 在校准时刻机体系中的表示。
     * 机头 f = 镜头方向(±X_body) 在水平面内的投影；俯仰轴 Y_body 不再与机头重合。
     */
    private void buildModel(float[] qInitArr, float[] upArr, int flip) {
        float ul = (float) Math.sqrt(upArr[0] * upArr[0] + upArr[1] * upArr[1] + upArr[2] * upArr[2]);
        if (ul < 1e-4f) ul = 1f;
        float yx = upArr[0] / ul, yy = upArr[1] / ul, yz = upArr[2] / ul;
        float[] f = lensForward(upArr, flip);
        // 右翼 X = Y × Z
        float xx = yy * f[2] - yz * f[1];
        float xy = yz * f[0] - yx * f[2];
        float xz = yx * f[1] - yy * f[0];

        float[] m0 = new float[16];
        m0[0] = xx;
        m0[1] = xy;
        m0[2] = xz;
        m0[3] = 0f;
        m0[4] = yx;
        m0[5] = yy;
        m0[6] = yz;
        m0[7] = 0f;
        m0[8] = f[0];
        m0[9] = f[1];
        m0[10] = f[2];
        m0[11] = 0f;
        m0[12] = 0f;
        m0[13] = 0f;
        m0[14] = 0f;
        m0[15] = 1f;

        float[] rq = new float[16];
        quatMat4(qInitArr, rq);
        System.arraycopy(m0, 0, mModel, 0, 16);          // C: 本地 -> W -> 校准时刻机体系
        Matrix.transposeM(mCamT, 0, m0, 0);              // C^T
        Matrix.multiplyMM(mModelF, 0, rq, 0, m0, 0);     // 本地 -> F
    }

    private void drawGeo(float[] mvp, FloatBuffer pb, FloatBuffer nb, FloatBuffer cb, int count) {
        if (count <= 0) return;
        GLES20.glUseProgram(prog);
        nrmMat[0] = 1f; nrmMat[1] = 0f; nrmMat[2] = 0f;
        nrmMat[3] = 0f; nrmMat[4] = 1f; nrmMat[5] = 0f;
        nrmMat[6] = 0f; nrmMat[7] = 0f; nrmMat[8] = 1f;
        GLES20.glUniformMatrix3fv(uNrm, 1, false, nrmMat, 0);
        GLES20.glUniformMatrix4fv(uMVP, 1, false, mvp, 0);
        GLES20.glUniform3f(uLight, 0.36f, 0.50f, 0.79f);
        GLES20.glUniform1f(uLit, 0f);   // 参照物原色直出（不乘光照）
        GLES20.glVertexAttribPointer(aPos, 3, GLES20.GL_FLOAT, false, 0, pb);
        GLES20.glEnableVertexAttribArray(aPos);
        GLES20.glVertexAttribPointer(aNrm, 3, GLES20.GL_FLOAT, false, 0, nb);
        GLES20.glEnableVertexAttribArray(aNrm);
        GLES20.glVertexAttribPointer(aCol, 3, GLES20.GL_FLOAT, false, 0, cb);
        GLES20.glEnableVertexAttribArray(aCol);
        GLES20.glDrawArrays(GLES20.GL_TRIANGLES, 0, count);
    }

    // ------------------------------------------------------------ 世界参照物（地平面+四面墙）

    private static final class Geo {
        float[] pos = new float[16384], nrm = new float[16384], col = new float[16384];
        int n = 0;        // 网格（地面网格+墙线）顶点数
        int groundN = 0;  // 地面底色顶点数（位于缓冲最前部）
        int fill = 0;

        void addTri(float x1, float y1, float z1, float x2, float y2, float z2,
                    float x3, float y3, float z3,
                    float nx, float ny, float nz, float r, float g, float b) {
            if (fill + 9 > pos.length) {
                int cap = Math.max(fill + 9, pos.length * 2);
                pos = Arrays.copyOf(pos, cap);
                nrm = Arrays.copyOf(nrm, cap);
                col = Arrays.copyOf(col, cap);
            }
            float[] xs = {x1, x2, x3}, ys = {y1, y2, y3}, zs = {z1, z2, z3};
            for (int i = 0; i < 3; i++) {
                pos[fill] = xs[i];
                pos[fill + 1] = ys[i];
                pos[fill + 2] = zs[i];
                nrm[fill] = nx;
                nrm[fill + 1] = ny;
                nrm[fill + 2] = nz;
                col[fill] = r;
                col[fill + 1] = g;
                col[fill + 2] = b;
                fill += 3;
            }
        }

        /** 墙面上的一条细线（p0->p1，法线取墙法线，线宽 t） */
        void addLine(float x0, float y0, float z0, float x1, float y1, float z1,
                     float nx, float ny, float nz, float t, float r, float g, float b) {
            float dx = x1 - x0, dy = y1 - y0, dz = z1 - z0;
            float wx = ny * dz - nz * dy, wy = nz * dx - nx * dz, wz = nx * dy - ny * dx;
            float l = (float) Math.sqrt(wx * wx + wy * wy + wz * wz);
            if (l < 1e-6f) return;
            wx = wx / l * t;
            wy = wy / l * t;
            wz = wz / l * t;
            addTri(x0 - wx, y0 - wy, z0 - wz, x0 + wx, y0 + wy, z0 + wz, x1 + wx, y1 + wy, z1 + wz,
                    nx, ny, nz, r, g, b);
            addTri(x0 - wx, y0 - wy, z0 - wz, x1 + wx, y1 + wy, z1 + wz, x1 - wx, y1 - wy, z1 - wz,
                    nx, ny, nz, r, g, b);
        }
    }

    private void buildRefs() {
        Geo g = refs;
        g.fill = 0;
        g.groundN = 0;
        float H = REF_HALF;   // 6
        float F = REF_FLOOR;  // -1.15

        // ---------- 1) 极淡地面底色（与白底只差一点点，形成“天空 / 地面”分区） ----------
        g.addTri(-H, F, H, H, F, H, H, F, -H, 0f, 1f, 0f, 0.976f, 0.982f, 0.990f);
        g.addTri(-H, F, H, H, F, -H, -H, F, -H, 0f, 1f, 0f, 0.976f, 0.982f, 0.990f);

        // ---------- 2) 地面细网格（1.0 一格，极淡；每 2 格略深，安静不抢戏） ----------
        float gy = F + 0.004f;
        float hw = 0.010f;
        for (int i = -6; i <= 6; i++) {
            boolean major = (i % 2 == 0);
            float r = major ? 0.78f : 0.87f;
            float gg = major ? 0.83f : 0.90f;
            float b = major ? 0.89f : 0.94f;
            float p = i * 1.0f;
            addFlat(g, -H, gy, p - hw, H, gy, p - hw, H, gy, p + hw, r, gg, b);
            addFlat(g, -H, gy, p - hw, H, gy, p + hw, -H, gy, p + hw, r, gg, b);
            addFlat(g, p - hw, gy, -H, p + hw, gy, -H, p + hw, gy, H, r, gg, b);
            addFlat(g, p - hw, gy, -H, p + hw, gy, H, p - hw, gy, H, r, gg, b);
        }

        // ---------- 3) 一条清晰的淡灰地平线（墙脚交线 = 世界水平参照） ----------
        float yb = F + 0.010f;
        float bt = 0.030f;
        float hr = 0.42f, hg = 0.50f, hb = 0.62f;
        addFlat(g, -H, yb, -H - bt, H, yb, -H - bt, H, yb, -H + bt, hr, hg, hb);
        addFlat(g, -H, yb, -H - bt, H, yb, -H + bt, -H, yb, -H + bt, hr, hg, hb);
        addFlat(g, -H - bt, yb, -H, -H - bt, yb, H, -H + bt, yb, H, hr, hg, hb);
        addFlat(g, -H - bt, yb, -H, -H + bt, yb, H, -H + bt, yb, -H, hr, hg, hb);
        addFlat(g, H - bt, yb, -H, H - bt, yb, H, H + bt, yb, H, hr, hg, hb);
        addFlat(g, H - bt, yb, -H, H + bt, yb, H, H + bt, yb, -H, hr, hg, hb);
        addFlat(g, -H, yb, H - bt, H, yb, H - bt, H, yb, H + bt, hr, hg, hb);
        addFlat(g, -H, yb, H - bt, H, yb, H + bt, -H, yb, H + bt, hr, hg, hb);

        g.n = g.fill / 3;
        gPosBuf = buf(new float[0]);
        gNrmBuf = buf(new float[0]);
        gColBuf = buf(new float[0]);
        refPosBuf = buf(Arrays.copyOf(g.pos, g.fill));
        refNrmBuf = buf(Arrays.copyOf(g.nrm, g.fill));
        refColBuf = buf(Arrays.copyOf(g.col, g.fill));
    }

    private static void addQuad(Geo g, float x1, float y1, float z1, float x2, float y2, float z2,
                                float x3, float y3, float z3, float x4, float y4, float z4,
                                float r, float gg, float b) {
        g.addTri(x1, y1, z1, x2, y2, z2, x3, y3, z3, 0f, 0f, 1f, r, gg, b);
        g.addTri(x1, y1, z1, x3, y3, z3, x4, y4, z4, 0f, 0f, 1f, r, gg, b);
    }

    /** 位于 z 平面的圆盘（三角扇近似） */
    private static void addDiscZ(Geo g, float cx, float cy, float z, float rad, float r, float gg, float b) {
        int SEG = 28;
        for (int i = 0; i < SEG; i++) {
            double a0 = 2.0 * Math.PI * i / SEG, a1 = 2.0 * Math.PI * (i + 1) / SEG;
            g.addTri(cx, cy, z,
                    cx + (float) (rad * Math.cos(a0)), cy + (float) (rad * Math.sin(a0)), z,
                    cx + (float) (rad * Math.cos(a1)), cy + (float) (rad * Math.sin(a1)), z,
                    0f, 0f, 1f, r, gg, b);
        }
    }

    private static void addFlat(Geo g, float x1, float y1, float z1, float x2, float y2, float z2,
                                float x3, float y3, float z3, float r, float gg, float b) {
        g.addTri(x1, y1, z1, x2, y2, z2, x3, y3, z3, 0f, 1f, 0f, r, gg, b);
    }

    /** 四元数 -> 4x4 列主序矩阵（仅旋转） */
    private static void quatMat4(float[] q, float[] out) {
        float w = q[0], x = q[1], y = q[2], z = q[3];
        float xx = x * x, yy = y * y, zz = z * z, xy = x * y, xz = x * z, yz = y * z;
        float wx = w * x, wy = w * y, wz = w * z;
        out[0] = 1f - 2f * (yy + zz);
        out[1] = 2f * (xy + wz);
        out[2] = 2f * (xz - wy);
        out[3] = 0f;
        out[4] = 2f * (xy - wz);
        out[5] = 1f - 2f * (xx + zz);
        out[6] = 2f * (yz + wx);
        out[7] = 0f;
        out[8] = 2f * (xz + wy);
        out[9] = 2f * (yz - wx);
        out[10] = 1f - 2f * (xx + yy);
        out[11] = 0f;
        out[12] = 0f;
        out[13] = 0f;
        out[14] = 0f;
        out[15] = 1f;
    }

    private static FloatBuffer buf(float[] a) {
        FloatBuffer fb = ByteBuffer.allocateDirect(a.length * 4).order(ByteOrder.nativeOrder()).asFloatBuffer();
        fb.put(a).position(0);
        return fb;
    }

    private static int link(String vs, String fs) {
        int v = shader(GLES20.GL_VERTEX_SHADER, vs);
        int f = shader(GLES20.GL_FRAGMENT_SHADER, fs);
        int p = GLES20.glCreateProgram();
        GLES20.glAttachShader(p, v);
        GLES20.glAttachShader(p, f);
        GLES20.glLinkProgram(p);
        GLES20.glDeleteShader(v);
        GLES20.glDeleteShader(f);
        return p;
    }

    private static int shader(int type, String src) {
        int s = GLES20.glCreateShader(type);
        GLES20.glShaderSource(s, src);
        GLES20.glCompileShader(s);
        return s;
    }
}
