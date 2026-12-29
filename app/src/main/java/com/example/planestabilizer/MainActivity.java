package com.example.planestabilizer;

import android.app.Activity;
import android.content.ComponentName;
import android.content.Intent;
import android.graphics.drawable.GradientDrawable;
import android.graphics.drawable.StateListDrawable;
import android.hardware.Sensor;
import android.hardware.SensorEvent;
import android.hardware.SensorEventListener;
import android.hardware.SensorManager;
import android.opengl.GLSurfaceView;
import android.os.Bundle;
import android.os.Handler;
import android.os.HandlerThread;
import android.os.Looper;
import android.os.SystemClock;
import android.util.Log;
import android.view.Gravity;
import android.view.View;
import android.view.WindowManager;
import android.widget.Button;
import android.widget.FrameLayout;
import android.widget.LinearLayout;
import android.widget.TextView;

import java.io.BufferedReader;
import java.io.InputStreamReader;
import java.util.Locale;

public class MainActivity extends Activity implements SensorEventListener {

    private static final String TAG = "PlaneStab";
    private static final String PREF = "plane_pref";
    private static final int ST_READY = 0, ST_CALIB = 1, ST_RUN = 2;
    private static final long CALIB_MS = 3000L;
    private static final float VENDOR_SIGN = 1f; // 厂商角度->本项目偏航的符号，实测标定
    private static final int INSET_DP = 150, INSET_MARGIN_DP = 16;

    private GLSurfaceView glView;
    private PlaneRenderer renderer;
    private FrameLayout root, calibOverlay;
    private TextView hud, insetLabel, calibStatus;
    private Button btnStart, btnCalib, btnAnchor;

    private SensorManager sm;
    private Sensor sAccel, sGyro;
    private HandlerThread sensorThread, anchorThread;
    private Handler sensorHandler, anchorHandler;
    private final Handler ui = new Handler(Looper.getMainLooper());

    private final MahonyAhrs ahrs = new MahonyAhrs();
    private volatile int state = ST_READY;

    // 校准累积（sensor 线程写，主线程读）
    private final double[] sumG = new double[3], sumG2 = new double[3], sumA = new double[3], sumA2 = new double[3];
    private int nG, nA;
    private long calibStartMs;
    private final float[] lastAccel = new float[]{0f, 0f, 9.8f};
    private long lastGyroTs = 0;
    private final float[] gyroBias = new float[3];
    private float gbMag = 0f;

    // 姿态输出
    private volatile float rollDeg = 0f, pitchDeg = 0f, yawRelDeg = 0f, errDeg = 0f;
    private volatile float[] rInit3 = {1f, 0f, 0f, 0f, 1f, 0f, 0f, 0f, 1f};
    /** 校准时刻重力向上方向（机体系单位向量） */
    private volatile float[] upCal = {0f, 0f, -1f};
    private volatile float gyroEma = 0f, accAmpEma = 0f;
    private volatile boolean staticOk = false;

    // 厂商锚点
    private volatile float v0 = Float.NaN;
    private volatile float yawAtLastAnchor = 0f;
    private volatile long lastAnchorMs = 0L;
    private volatile long lastAnchorTryMs = 0L;
    private volatile boolean anchorBusy = false;
    private volatile String anchorState = "待同步";

    private long lastLogMs = 0L;

    // ------------------------------------------------------------------ UI

    private int dp(float v) {
        return Math.round(v * getResources().getDisplayMetrics().density);
    }

    private StateListDrawable makeBg() {
        GradientDrawable n = new GradientDrawable();
        n.setColor(0xF7F7F9FC);
        n.setCornerRadius(dp(10));
        n.setStroke(dp(1), 0xFF31465E);
        GradientDrawable f = new GradientDrawable();
        f.setColor(0xFFE1ECFA);
        f.setCornerRadius(dp(10));
        f.setStroke(dp(1), 0xFF1C4F93);
        StateListDrawable s = new StateListDrawable();
        s.addState(new int[]{android.R.attr.state_focused}, f);
        s.addState(new int[]{android.R.attr.state_pressed}, f);
        s.addState(new int[]{}, n);
        return s;
    }

    private Button makeButton(String text) {
        Button b = new Button(this);
        b.setText(text);
        b.setTextSize(14);
        b.setTextColor(0xFF14202E);
        b.setAllCaps(false);
        b.setPadding(dp(20), dp(10), dp(20), dp(10));
        b.setBackground(makeBg());
        return b;
    }

    @Override
    protected void onCreate(Bundle b) {
        super.onCreate(b);
        getWindow().addFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON);

        root = new FrameLayout(this);
        root.setBackgroundColor(0xFFFFFFFF);

        glView = new GLSurfaceView(this);
        glView.setEGLContextClientVersion(2);
        glView.setEGLConfigChooser(8, 8, 8, 8, 16, 0);
        renderer = new PlaneRenderer();
        renderer.flipSign = getSharedPreferences(PREF, MODE_PRIVATE).getInt("flip", 1) >= 0 ? 1 : -1;
        glView.setRenderer(renderer);
        glView.setRenderMode(GLSurfaceView.RENDERMODE_CONTINUOUSLY);
        root.addView(glView, new FrameLayout.LayoutParams(-1, -1));
        glView.addOnLayoutChangeListener(new View.OnLayoutChangeListener() {
            @Override
            public void onLayoutChange(View v, int l, int t, int r, int b, int ol, int ot, int or, int ob) {
                int size = dp(INSET_DP), m = dp(INSET_MARGIN_DP);
                renderer.setInsetRect((r - l) - m - size, m, size);
            }
        });

        hud = new TextView(this);
        hud.setTextColor(0xFF0E1824);
        hud.setTextSize(15);
        hud.setLineSpacing(0f, 1.25f);
        FrameLayout.LayoutParams hp = new FrameLayout.LayoutParams(
                FrameLayout.LayoutParams.WRAP_CONTENT, FrameLayout.LayoutParams.WRAP_CONTENT,
                Gravity.TOP | Gravity.START);
        hp.leftMargin = dp(26);
        hp.topMargin = dp(22);
        root.addView(hud, hp);

        insetLabel = new TextView(this);
        insetLabel.setTextColor(0xFF3A4B60);
        insetLabel.setTextSize(12);
        insetLabel.setText("侧视 · 姿态");
        FrameLayout.LayoutParams ip = new FrameLayout.LayoutParams(
                FrameLayout.LayoutParams.WRAP_CONTENT, FrameLayout.LayoutParams.WRAP_CONTENT,
                Gravity.TOP | Gravity.END);
        ip.rightMargin = dp(INSET_MARGIN_DP + 10);
        ip.topMargin = dp(INSET_MARGIN_DP + 6);
        root.addView(insetLabel, ip);

        LinearLayout bar = new LinearLayout(this);
        bar.setOrientation(LinearLayout.HORIZONTAL);
        btnCalib = makeButton("重新校准");
        btnAnchor = makeButton("同步偏航");
        LinearLayout.LayoutParams blp = new LinearLayout.LayoutParams(
                LinearLayout.LayoutParams.WRAP_CONTENT, LinearLayout.LayoutParams.WRAP_CONTENT);
        blp.rightMargin = dp(14);
        bar.addView(btnCalib, blp);
        bar.addView(btnAnchor, new LinearLayout.LayoutParams(
                LinearLayout.LayoutParams.WRAP_CONTENT, LinearLayout.LayoutParams.WRAP_CONTENT));
        FrameLayout.LayoutParams bp = new FrameLayout.LayoutParams(
                FrameLayout.LayoutParams.WRAP_CONTENT, FrameLayout.LayoutParams.WRAP_CONTENT,
                Gravity.BOTTOM | Gravity.CENTER_HORIZONTAL);
        bp.bottomMargin = dp(14);
        root.addView(bar, bp);

        // 校准遮罩
        calibOverlay = new FrameLayout(this);
        calibOverlay.setBackgroundColor(0xF7FFFFFF);
        LinearLayout box = new LinearLayout(this);
        box.setOrientation(LinearLayout.VERTICAL);
        box.setGravity(Gravity.CENTER_HORIZONTAL);
        TextView prompt = new TextView(this);
        prompt.setText("起飞前校准\n\n请把投影仪平稳放好\n点击“开始校准”后保持静止 3 秒\n（采集陀螺零偏，建立水平基准）\n\n校准后：飞机姿态直接反映投影仪姿态\n机尾朝向观察者、机头背离镜头\n偏航 = 偏离原航线的角度，俯仰 / 滚转同向\n右上角为飞机侧视图（与主视图姿态一致）");
        prompt.setTextColor(0xFF0E1824);
        prompt.setTextSize(17);
        prompt.setGravity(Gravity.CENTER);
        prompt.setLineSpacing(0f, 1.3f);
        box.addView(prompt);
        calibStatus = new TextView(this);
        calibStatus.setTextColor(0xFF475B72);
        calibStatus.setTextSize(14);
        calibStatus.setGravity(Gravity.CENTER);
        LinearLayout.LayoutParams sp = new LinearLayout.LayoutParams(
                LinearLayout.LayoutParams.WRAP_CONTENT, LinearLayout.LayoutParams.WRAP_CONTENT);
        sp.topMargin = dp(16);
        box.addView(calibStatus, sp);
        btnStart = makeButton("开始校准");
        LinearLayout.LayoutParams sbp = new LinearLayout.LayoutParams(dp(200), LinearLayout.LayoutParams.WRAP_CONTENT);
        sbp.topMargin = dp(20);
        box.addView(btnStart, sbp);
        calibOverlay.addView(box, new FrameLayout.LayoutParams(
                dp(760), FrameLayout.LayoutParams.WRAP_CONTENT, Gravity.CENTER));
        root.addView(calibOverlay, new FrameLayout.LayoutParams(-1, -1));

        setContentView(root);

        btnStart.setOnClickListener(new View.OnClickListener() {
            @Override
            public void onClick(View v) {
                startCalib();
            }
        });
        btnCalib.setOnClickListener(new View.OnClickListener() {
            @Override
            public void onClick(View v) {
                resetToCalib();
            }
        });
        btnAnchor.setOnClickListener(new View.OnClickListener() {
            @Override
            public void onClick(View v) {
                if (state == ST_RUN && anchorHandler != null) {
                    anchorHandler.post(new Runnable() {
                        @Override
                        public void run() {
                            doAnchor(Float.isNaN(v0));
                        }
                    });
                }
            }
        });

        btnStart.requestFocus();
    }

    // ------------------------------------------------------------ lifecycle

    @Override
    protected void onResume() {
        super.onResume();
        if (sensorThread == null) {
            sensorThread = new HandlerThread("imu");
            sensorThread.start();
            sensorHandler = new Handler(sensorThread.getLooper());
            anchorThread = new HandlerThread("anchor");
            anchorThread.start();
            anchorHandler = new Handler(anchorThread.getLooper());
        }
        sm = (SensorManager) getSystemService(SENSOR_SERVICE);
        if (sAccel == null) {
            sAccel = sm.getDefaultSensor(Sensor.TYPE_ACCELEROMETER);
            sGyro = sm.getDefaultSensor(Sensor.TYPE_GYROSCOPE);
        }
        if (sAccel != null) sm.registerListener(this, sAccel, SensorManager.SENSOR_DELAY_GAME, sensorHandler);
        if (sGyro != null) sm.registerListener(this, sGyro, SensorManager.SENSOR_DELAY_GAME, sensorHandler);
        lastGyroTs = 0;
        glView.onResume();
        ui.removeCallbacks(hudTick);
        ui.post(hudTick);
        if (state == ST_CALIB) startCalib();
        anchorHandler.removeCallbacks(anchorLoop);
        anchorHandler.post(anchorLoop);
    }

    @Override
    protected void onPause() {
        ui.removeCallbacks(hudTick);
        ui.removeCallbacks(calibTick);
        if (sm != null) sm.unregisterListener(this);
        glView.onPause();
        if (anchorHandler != null) anchorHandler.removeCallbacks(anchorLoop);
        super.onPause();
    }

    @Override
    protected void onDestroy() {
        if (sensorThread != null) sensorThread.quitSafely();
        if (anchorThread != null) anchorThread.quitSafely();
        super.onDestroy();
    }

    // ------------------------------------------------------------ 校准

    private void resetToCalib() {
        state = ST_READY;
        calibOverlay.setVisibility(View.VISIBLE);
        calibStatus.setText("");
        btnStart.setEnabled(true);
        btnStart.setText("开始校准");
        btnStart.requestFocus();
    }

    private void startCalib() {
        nG = 0;
        nA = 0;
        for (int i = 0; i < 3; i++) {
            sumG[i] = sumG2[i] = sumA[i] = sumA2[i] = 0;
        }
        calibStartMs = SystemClock.uptimeMillis();
        state = ST_CALIB;
        btnStart.setEnabled(false);
        btnStart.setText("采集中…");
        calibStatus.setText("采集中… 0.0 / 3.0 s（请保持静止）");
        ui.removeCallbacks(calibTick);
        ui.post(calibTick);
    }

    private final Runnable calibTick = new Runnable() {
        @Override
        public void run() {
            if (state != ST_CALIB) return;
            long el = SystemClock.uptimeMillis() - calibStartMs;
            if (el >= CALIB_MS) {
                finishCalib();
                return;
            }
            calibStatus.setText(String.format(Locale.US, "采集中… %.1f / %.1f s（请保持静止）",
                    el / 1000f, CALIB_MS / 1000f));
            ui.postDelayed(this, 100);
        }
    };

    private void finishCalib() {
        state = ST_READY; // 停止累积
        int ng = nG, na = nA;
        if (ng < 60 || na < 30) {
            btnStart.setEnabled(true);
            btnStart.setText("开始校准");
            calibStatus.setText("采样不足（" + ng + "/" + na + "），请重试");
            return;
        }
        float[] bias = new float[3];
        float gStdMax = 0f;
        for (int i = 0; i < 3; i++) {
            double m = sumG[i] / ng;
            bias[i] = (float) m;
            double var = sumG2[i] / ng - m * m;
            gStdMax = Math.max(gStdMax, (float) Math.sqrt(Math.max(0, var)));
        }
        float[] am = new float[3];
        for (int i = 0; i < 3; i++) am[i] = (float) (sumA[i] / na);
        float mag = (float) Math.sqrt(am[0] * am[0] + am[1] * am[1] + am[2] * am[2]);

        if (gStdMax > 0.035f) {
            btnStart.setEnabled(true);
            btnStart.setText("重新开始");
            calibStatus.setText(String.format(Locale.US, "检测到移动（陀螺波动 %.3f rad/s），请保持静止后重试", gStdMax));
            return;
        }
        if (Math.abs(mag - 9.80665f) > 0.5f) {
            btnStart.setEnabled(true);
            btnStart.setText("重新开始");
            calibStatus.setText(String.format(Locale.US, "加速度模长异常（%.2f m/s²），请检查设备后重试", mag));
            return;
        }

        float[] up = {am[0] / mag, am[1] / mag, am[2] / mag};
        float[] qi = MahonyAhrs.shortestArc(up, new float[]{0f, 0f, 1f});
        synchronized (ahrs) {
            ahrs.setGyroBias(bias[0], bias[1], bias[2]);
            ahrs.reset(qi);
        }
        gyroBias[0] = bias[0];
        gyroBias[1] = bias[1];
        gyroBias[2] = bias[2];
        gbMag = (float) Math.sqrt(bias[0] * bias[0] + bias[1] * bias[1] + bias[2] * bias[2]);
        rInit3 = MahonyAhrs.quatToMat3(qi);
        upCal = new float[]{up[0], up[1], up[2]};
        rollDeg = 0f;
        pitchDeg = 0f;
        yawRelDeg = 0f;

        renderer.setCalibrated(qi, upCal);
        renderer.setAttitude(new float[]{qi[0], qi[1], qi[2], qi[3]});

        v0 = Float.NaN;
        anchorState = "待同步";
        anchorBusy = false;
        gyroEma = 0f;
        accAmpEma = 0f;
        staticOk = false;
        lastAnchorMs = 0L;
        lastAnchorTryMs = 0L;

        state = ST_RUN;
        calibOverlay.setVisibility(View.GONE);
        btnStart.setEnabled(true);
        btnStart.setText("开始校准");
        btnCalib.requestFocus();

        Log.i(TAG, String.format(Locale.US,
                "calibrated: nG=%d nA=%d bias=(%.5f,%.5f,%.5f) gStd=%.4f up=(%.4f,%.4f,%.4f) |a|=%.3f",
                ng, na, bias[0], bias[1], bias[2], gStdMax, up[0], up[1], up[2], mag));

        anchorHandler.post(new Runnable() {
            @Override
            public void run() {
                doAnchor(true);
            }
        });
    }

    // ------------------------------------------------------------ sensors

    @Override
    public void onSensorChanged(SensorEvent e) {
        int t = e.sensor.getType();
        if (t == Sensor.TYPE_ACCELEROMETER) {
            float ax = e.values[0], ay = e.values[1], az = e.values[2];
            lastAccel[0] = ax;
            lastAccel[1] = ay;
            lastAccel[2] = az;
            if (state == ST_CALIB) {
                sumA[0] += ax;
                sumA[1] += ay;
                sumA[2] += az;
                sumA2[0] += ax * ax;
                sumA2[1] += ay * ay;
                sumA2[2] += az * az;
                nA++;
            } else if (state == ST_RUN) {
                float mag = (float) Math.sqrt(ax * ax + ay * ay + az * az);
                accAmpEma += 0.06f * (Math.abs(mag - 9.80665f) - accAmpEma);
                staticOk = gyroEma < 0.05f && accAmpEma < 0.35f;
            }
        } else if (t == Sensor.TYPE_GYROSCOPE) {
            float gx = e.values[0], gy = e.values[1], gz = e.values[2];
            if (state == ST_CALIB) {
                sumG[0] += gx;
                sumG[1] += gy;
                sumG[2] += gz;
                sumG2[0] += gx * gx;
                sumG2[1] += gy * gy;
                sumG2[2] += gz * gz;
                nG++;
                return;
            }
            if (state != ST_RUN) return;
            float dt = lastGyroTs == 0 ? 0.02f : (e.timestamp - lastGyroTs) * 1e-9f;
            lastGyroTs = e.timestamp;
            float gm = (float) Math.sqrt(gx * gx + gy * gy + gz * gz);
            gyroEma += 0.06f * (Math.abs(gm - gbMag) - gyroEma);
            boolean st = gyroEma < 0.045f && accAmpEma < 0.35f;
            staticOk = st;

            synchronized (ahrs) {
                ahrs.update(gx, gy, gz, lastAccel[0], lastAccel[1], lastAccel[2], dt, st);
                float[] qq = ahrs.q;
                float[] qc = {qq[0], qq[1], qq[2], qq[3]};
                float[] r = MahonyAhrs.quatToMat3(qc);   // body -> F
                float[] rel = mul3(trans3(rInit3), r);   // body -> 校准时刻机体系
                float[] eu = MahonyAhrs.eulerDeg(rel);
                rollDeg = eu[0];
                pitchDeg = eu[1];
                // 偏航：镜头前向在水平面内相对校准时刻转过的角度（绕世界 +Z 为正）
                float[] fwd = PlaneRenderer.lensForward(upCal, renderer.flipSign);
                float[] h0 = mulVec3(rInit3, fwd);
                float[] h1 = mulVec3(r, fwd);
                float dh = (float) Math.toDegrees(Math.atan2(
                        h0[0] * h1[1] - h0[1] * h1[0],
                        h0[0] * h1[0] + h0[1] * h1[1]));
                yawRelDeg = dh;
                renderer.yawRelDeg = dh;
                renderer.setAttitude(qc);

                float am = (float) Math.sqrt(lastAccel[0] * lastAccel[0] + lastAccel[1] * lastAccel[1]
                        + lastAccel[2] * lastAccel[2]);
                if (am > 1f) {
                    float d = (lastAccel[0] * r[6] + lastAccel[1] * r[7] + lastAccel[2] * r[8]) / am;
                    if (d > 1f) d = 1f;
                    if (d < -1f) d = -1f;
                    errDeg = (float) Math.toDegrees(Math.acos(d));
                }
            }
        }
    }

    @Override
    public void onAccuracyChanged(Sensor sensor, int accuracy) {
    }

    // ------------------------------------------------------------ 厂商锚点

    private final Runnable anchorLoop = new Runnable() {
        @Override
        public void run() {
            try {
                if (state == ST_RUN && !anchorBusy && staticOk) {
                    long now = SystemClock.uptimeMillis();
                    if (Float.isNaN(v0)) {
                        if (now - lastAnchorTryMs > 1500L) {
                            lastAnchorTryMs = now;
                            doAnchor(true);
                        }
                    } else {
                        float yawDiff = Math.abs(wrapDeg(yawRelDeg - yawAtLastAnchor));
                        if (yawDiff > 0.8f && now - lastAnchorTryMs > 3000L) {
                            lastAnchorTryMs = now;
                            doAnchor(false);
                        }
                    }
                }
            } catch (Throwable tr) {
                Log.w(TAG, "anchorLoop", tr);
            }
            anchorHandler.postDelayed(this, 250);
        }
    };

    private void doAnchor(boolean baseline) {
        if (state != ST_RUN || anchorBusy) return;
        anchorBusy = true;
        try {
            String vb = readProp("persist.sys.angle");
            startVendorFlow();
            Thread.sleep(1100L);
            String va = readProp("persist.sys.angle");
            float v = parseFloat(va);
            Log.i(TAG, "anchor baseline=" + baseline + " before=" + vb + " after=" + va
                    + " ourYaw=" + String.format(Locale.US, "%.2f", yawRelDeg));
            if (Float.isNaN(v)) {
                anchorState = "不可用（读取失败）";
                return;
            }
            if (baseline || Float.isNaN(v0)) {
                v0 = v;
                anchorState = String.format(Locale.US, "已同步 · 基准 v0=%.2f", v);
            } else {
                // 厂商角 yawV = 绕机体系 +Z 的转角；本项目 yawRel 是绕世界 +Z 的航向角，两者符号相反
                float vendorYaw = VENDOR_SIGN * (v - v0);
                float e = wrapDeg(-vendorYaw - yawRelDeg);
                if (Math.abs(e) < 0.35f) {
                    anchorState = String.format(Locale.US, "已同步 (残差 %+.2f°)", e);
                } else if (Math.abs(e) < 25f) {
                    synchronized (ahrs) {
                        ahrs.applyYawOffset((float) Math.toRadians(e));
                        float[] qq = ahrs.q;
                        renderer.setAttitude(new float[]{qq[0], qq[1], qq[2], qq[3]});
                    }
                    anchorState = String.format(Locale.US, "已同步 e=%+.2f° v=%.2f", e, v);
                    yawRelDeg = wrapDeg(yawRelDeg + e);
                    renderer.yawRelDeg = yawRelDeg;
                } else {
                    anchorState = String.format(Locale.US, "偏差过大跳过 e=%+.1f°", e);
                }
            }
            lastAnchorMs = SystemClock.uptimeMillis();
            yawAtLastAnchor = yawRelDeg;
        } catch (Throwable tr) {
            anchorState = "失败";
            Log.w(TAG, "anchor fail", tr);
        } finally {
            anchorBusy = false;
        }
    }

    private void startVendorFlow() {
        try {
            Intent i = new Intent();
            i.setComponent(new ComponentName("com.asu.asuautofunction", "com.asu.asuautofunction.AsuSessionService"));
            i.setAction("com.asu.projector.focus.AUTO_FOCUS");
            i.putExtra("type", 0);
            i.putExtra("flag", 0);
            startService(i);
        } catch (Exception e) {
            Log.w(TAG, "startVendorFlow failed", e);
        }
    }

    private static String readProp(String name) {
        try {
            Process p = Runtime.getRuntime().exec(new String[]{"getprop", name});
            BufferedReader r = new BufferedReader(new InputStreamReader(p.getInputStream()));
            String s = r.readLine();
            p.waitFor();
            return s == null ? "" : s.trim();
        } catch (Exception e) {
            return "";
        }
    }

    private static float parseFloat(String s) {
        try {
            return Float.parseFloat(s.trim());
        } catch (Exception e) {
            return Float.NaN;
        }
    }

    private static float wrapDeg(float a) {
        a %= 360f;
        if (a > 180f) a -= 360f;
        if (a < -180f) a += 360f;
        return a;
    }

    /** 3x3 行优先矩阵乘向量 */
    private static float[] mulVec3(float[] m, float[] v) {
        return new float[]{
                m[0] * v[0] + m[1] * v[1] + m[2] * v[2],
                m[3] * v[0] + m[4] * v[1] + m[5] * v[2],
                m[6] * v[0] + m[7] * v[1] + m[8] * v[2]
        };
    }

    /** 3x3 行优先乘法 */
    private static float[] mul3(float[] a, float[] b) {
        float[] o = new float[9];
        for (int i = 0; i < 3; i++) {
            for (int j = 0; j < 3; j++) {
                o[i * 3 + j] = a[i * 3] * b[j] + a[i * 3 + 1] * b[3 + j] + a[i * 3 + 2] * b[6 + j];
            }
        }
        return o;
    }

    /** 3x3 转置 */
    private static float[] trans3(float[] a) {
        return new float[]{a[0], a[3], a[6], a[1], a[4], a[7], a[2], a[5], a[8]};
    }

    // ------------------------------------------------------------ HUD

    private final Runnable hudTick = new Runnable() {
        @Override
        public void run() {
            if (state == ST_RUN) {
                hud.setText(String.format(Locale.US,
                        "俯仰 %+.1f°   横滚 %+.1f°   偏航 %+.1f°\n陀螺零偏 %.4f %.4f %.4f rad/s\n偏航锚点  %s",
                        pitchDeg, rollDeg, yawRelDeg, gyroBias[0], gyroBias[1], gyroBias[2], anchorState));
                long now = SystemClock.uptimeMillis();
                if (now - lastLogMs >= 1000L) {
                    lastLogMs = now;
                    Log.i(TAG, String.format(Locale.US,
                            "att roll=%.2f pitch=%.2f yaw=%.2f err=%.2f static=%b gyroE=%.4f accE=%.3f anchor=[%s]",
                            rollDeg, pitchDeg, yawRelDeg, errDeg, staticOk, gyroEma, accAmpEma, anchorState));
                }
            } else {
                hud.setText("");
            }
            ui.postDelayed(this, 200);
        }
    };
}
