using System;
using System.IO;
using UnityEngine;
using UnityEngine.InputSystem;

namespace RoboMini
{
    public sealed class ArenaDriver : MonoBehaviour
    {
        public RobotRig robot;
        public RobotRig[] variants;
        public Rigidbody body;
        public VehiclePhysics vehicle;
        public LauncherSimulation launcher;
        public Camera viewCamera, sensorCamera;
        public Rigidbody[] resources;
        public Transform[] rotors;
        public Vector3[] rotorAxes;
        public Font hudFont;
        public bool paused, showHelp = true, hideHud;
        public int view;
        public Vector3 velocity;
        public float speed, yawRate, fps;
        public string notice = "";
        public Vector3 remoteDrive;
        public float remoteUntil;
        float orbitYaw = -28, orbitPitch = 24, orbitDistance = 1.25f;
        Vector3 spawn;
        Quaternion spawnRotation;
        Vector3[] resourcePositions;
        Quaternion[] resourceRotations;
        GUIStyle titleStyle, textStyle, smallStyle;
        Texture2D panel;
        bool focused = true;
        float noticeUntil, fpsTime;
        int frames;
        Vector3 measuredSize;
        public static bool Held(Key key) => Keyboard.current != null && Keyboard.current[key].isPressed;
        public static bool Pressed(Key key) => Keyboard.current != null && Keyboard.current[key].wasPressedThisFrame;
        static float Axis(Key positive, Key negative) => (Held(positive) ? 1 : 0) - (Held(negative) ? 1 : 0);
        void Start()
        {
            Application.targetFrameRate = 90;
            Application.runInBackground = true;
            spawn = body.transform.position; spawnRotation = body.transform.rotation;
            focused = Application.isFocused;
            resourcePositions = new Vector3[resources.Length]; resourceRotations = new Quaternion[resources.Length];
            for (int i = 0; i < resources.Length; i++) { resourcePositions[i] = resources[i].position; resourceRotations[i] = resources[i].rotation; }
            UpdateCamera(true);
            StartCoroutine(PlatformRecording.Run(this));
        }
        void OnApplicationFocus(bool value)
        {
            focused = value;
            if (!value) { velocity = Vector3.zero; yawRate = 0; remoteUntil = 0; }
        }
        void Update()
        {
            float dt = Mathf.Min(Time.deltaTime, .05f);
            frames++; fpsTime += Time.unscaledDeltaTime;
            if (fpsTime >= .5f) { fps = frames / fpsTime; fpsTime = 0; frames = 0; measuredSize = robot.envelope.Measure().size; }
            if (Pressed(Key.Escape)) paused = !paused;
            Time.timeScale = paused ? 0 : 1;
            if (Pressed(Key.H)) showHelp = !showHelp;
            if (Pressed(Key.F4)) hideHud = !hideHud;
            if (Pressed(Key.Digit1)) view = 0;
            if (Pressed(Key.Digit2)) view = 1;
            if (Pressed(Key.Digit3)) view = 2;
            if (Pressed(Key.Digit4)) view = 3;
            if (Pressed(Key.Digit5)) view = 4;
            if (Pressed(Key.F12)) Capture();
            if (Pressed(Key.R)) ResetWorld();
            Vector3 input = Vector3.zero;
            if (!paused && (focused || Time.unscaledTime < remoteUntil))
            {
                input = Time.unscaledTime < remoteUntil ? remoteDrive : new Vector3(Axis(Key.E, Key.Q), Axis(Key.D, Key.A), Axis(Key.W, Key.S));
                if (Held(Key.Space)) { input = Vector3.zero; velocity = Vector3.zero; yawRate = 0; remoteUntil = 0; }
                if (Pressed(Key.Tab)) robot.selected = (robot.selected + 1) % robot.ArmCount;
                if (Pressed(Key.F2)) SwitchRobot();
                if (Pressed(Key.G)) robot.ToggleGripper(resources);
                if (Pressed(Key.Home)) robot.Home();
                robot.MoveTarget(new Vector3(Axis(Key.L, Key.J), Axis(Key.U, Key.O), Axis(Key.I, Key.K)) * dt * .12f);
            }
            Move(input, dt, Held(Key.LeftShift));
            if (Mouse.current != null)
            {
                if (Mouse.current.rightButton.isPressed)
                {
                    Vector2 delta = Mouse.current.delta.ReadValue();
                    orbitYaw += delta.x * .18f; orbitPitch = Mathf.Clamp(orbitPitch - delta.y * .12f, 5, 75);
                }
                orbitDistance = Mathf.Clamp(orbitDistance - Mouse.current.scroll.ReadValue().y * .002f, .8f, 4);
            }
        }
        public void Move(Vector3 input, float dt, bool boost)
        {
            vehicle.command = input; vehicle.boost = boost;
            vehicle.brake = paused || Held(Key.Space) || input.sqrMagnitude < .0001f;
            velocity = body.transform.InverseTransformDirection(body.linearVelocity);
            yawRate = Vector3.Dot(body.angularVelocity, body.transform.up);
            speed = new Vector2(velocity.x, velocity.z).magnitude;
            robot.AnimateWheels(velocity, yawRate, dt);
        }
        void FixedUpdate() { if (!paused) robot.Tick(Time.fixedDeltaTime); }
        void OnDisable() { Time.timeScale = 1; }
        void LateUpdate() => UpdateCamera(false);
        public void UpdateCamera(bool snap)
        {
            Vector3 pos, target;
            bool sensorView = view == 1 || view == 3;
            Camera source = view == 3 ? launcher.sensorCamera : sensorCamera;
            if (sensorView)
            {
                pos = source.transform.position;
                target = pos + source.transform.forward * 10;
            }
            else if (view == 2) { pos = new Vector3(5.8f, 6.2f, -5.6f); target = new Vector3(0, .2f, 0); }
            else if (view == 4)
            {
                target = launcher.pitchPivot.position + new Vector3(-.25f,.10f,0);
                pos = launcher.transform.position + new Vector3(.95f,.8f,-1.15f);
            }
            else
            {
                target = body.transform.position + Vector3.up * .2f;
                pos = target + body.transform.rotation * Quaternion.Euler(orbitPitch, orbitYaw, 0) * Vector3.back * orbitDistance;
            }
            float t = snap || sensorView ? 1 : 1 - Mathf.Exp(-Time.unscaledDeltaTime * 10);
            viewCamera.transform.position = Vector3.Lerp(viewCamera.transform.position, pos, t);
            viewCamera.transform.rotation = Quaternion.Slerp(viewCamera.transform.rotation, Quaternion.LookRotation(target - viewCamera.transform.position, Vector3.up), t);
            viewCamera.ResetProjectionMatrix();
            viewCamera.rect = new Rect(0,0,1,1);
            viewCamera.cullingMask = sensorView ? ~(1 << 12) : -1;
            viewCamera.GetComponent<UnityEngine.Rendering.Universal.UniversalAdditionalCameraData>().renderPostProcessing = !sensorView;
            if (sensorView)
            {
                float aspect=4f/3f, screenAspect=(float)Screen.width/Screen.height;
                source.GetComponent<IndustrialCamera>().Apply(viewCamera,1440,1080);
                viewCamera.rect=screenAspect>aspect ? new Rect((1-aspect/screenAspect)/2,0,aspect/screenAspect,1) : new Rect(0,(1-screenAspect/aspect)/2,1,screenAspect/aspect);
            }
            else { viewCamera.usePhysicalProperties=false; viewCamera.allowHDR=true; viewCamera.allowMSAA=true; viewCamera.ResetAspect(); viewCamera.fieldOfView=52; }
        }
        public void ResetWorld()
        {
            robot.Home(); vehicle.ResetPose(spawn, spawnRotation); robot.physicsRig.Synchronize(true);
            velocity = Vector3.zero; yawRate = 0; remoteUntil = 0;
            launcher.ResetTraining();
            for (int i = 0; i < resources.Length; i++)
            {
                var rb = resources[i]; rb.linearVelocity = Vector3.zero; rb.angularVelocity = Vector3.zero;
                rb.position = resourcePositions[i]; rb.rotation = resourceRotations[i];
            }
            Notify("场景已复位");
        }
        public void SwitchRobot()
        {
            int index = Array.IndexOf(variants, robot);
            for (int s = 0; s < robot.ArmCount; s++) robot.Release(s);
            robot.gameObject.SetActive(false);
            robot = variants[(index + 1) % variants.Length]; robot.gameObject.SetActive(true);
            robot.Initialize();
            robot.Home();
            Notify(robot.singleArm ? "已切换：OpenMANIPULATOR-X 四自由度单臂" : "已切换：OpenArm 双七自由度机械臂");
        }
        public void Notify(string text) { notice = text; noticeUntil = Time.unscaledTime + 4; }
        public void Capture()
        {
            string folder = Path.Combine(Application.persistentDataPath, "Captures"); Directory.CreateDirectory(folder);
            string path = Path.Combine(folder, DateTime.Now.ToString("yyyyMMdd_HHmmss") + ".png");
            ScreenCapture.CaptureScreenshot(path); Notify("截图保存到 " + path);
        }
        void OnGUI()
        {
            if (view==3 || view==1)
            {
                var preview=GetComponent<VisionBridge>().GetPreview(view==3?"launcher":"vehicle");
                if(preview)
                {
                    GUI.DrawTexture(new Rect(0,0,Screen.width,Screen.height),Texture2D.blackTexture);
                    GUI.DrawTexture(new Rect(0,0,Screen.width,Screen.height),preview,ScaleMode.ScaleToFit);
                }
            }
            if (hideHud) return;
            if (panel == null)
            {
                panel = new Texture2D(1, 1); panel.SetPixel(0, 0, new Color(.025f, .035f, .045f, .86f)); panel.Apply();
                titleStyle = new GUIStyle { font = hudFont, fontSize = 22, normal = { textColor = Color.white } };
                textStyle = new GUIStyle { font = hudFont, fontSize = 15, normal = { textColor = new Color(.86f, .9f, .93f) } };
                smallStyle = new GUIStyle(textStyle) { fontSize = 12, normal = { textColor = new Color(.6f, .7f, .78f) } };
            }
            float scale = Mathf.Clamp(Screen.height / 900f, .75f, 1.6f);
            GUI.matrix = Matrix4x4.Scale(new Vector3(scale, scale, 1));
            float w = Screen.width / scale, h = Screen.height / scale;
            GUI.DrawTexture(new Rect(22, 22, 330, 112), panel);
            GUI.Label(new Rect(38, 34, 310, 28), "ROBOMINI 2027", titleStyle);
            GUI.Label(new Rect(38, 67, 310, 25), robot.singleArm ? "四自由度单臂  /  场地实景驾驶" : "双臂工程机器人  /  场地实景驾驶", textStyle);
            GUI.Label(new Rect(38, 102, 310, 20), $"{speed:F2} m/s     {fps:F0} FPS     {(paused ? "已暂停" : "运行中")}", smallStyle);
            GUI.DrawTexture(new Rect(w - 292, 22, 270, 144), panel);
            var arm = robot.arms[robot.selected];
            GUI.Label(new Rect(w - 276, 36, 255, 24), $"{(robot.singleArm ? "单臂" : robot.selected == 0 ? "左臂" : "右臂")}   ·   {(arm.open ? "夹爪打开" : arm.held ? "已夹持" : "夹爪闭合")}", textStyle);
            GUI.Label(new Rect(w - 276, 68, 255, 21), $"{new[] { "跟车视角", "车载相机", "全场视角", "海康瞄准相机", "发射架视角" }[view]}    |    {(robot.motionBlocked ? "运动受限" : "物理运行")}", smallStyle);
            GUI.Label(new Rect(w - 276, 94, 255, 21), $"当前外廓  {measuredSize.z * 1000:F0} × {measuredSize.x * 1000:F0} × {measuredSize.y * 1000:F0} mm", smallStyle);
            GUI.Label(new Rect(w - 276, 122, 255, 21), "收拢 300×300×400 · 展开 600×600×700", smallStyle);
            GUI.DrawTexture(new Rect(w-337,184,315,168),panel);
            GUI.Label(new Rect(w-321,197,290,25), $"固定发射架  ·  {launcher.OwnBank.ModeName}",textStyle);
            GUI.Label(new Rect(w-321,225,290,22), $"Yaw {launcher.yawDeg:F1}°  Pitch {launcher.pitchDeg:F1}°  {launcher.exitSpeed:F1}m/s",smallStyle);
            GUI.Label(new Rect(w-321,248,290,22), $"弹丸 {launcher.Ammo}   分数 {launcher.OwnBank.score}   激活 {launcher.OwnBank.round.hits}/5",smallStyle);
            GUI.Label(new Rect(w-321,272,290,22), "方向键 瞄准  Enter 发球  [ / ] 初速",smallStyle);
            GUI.Label(new Rect(w-321,294,290,22), "4 相机  5 发射架  F3 训练模式  B 补弹",smallStyle);
            GUI.Label(new Rect(w-321,322,290,22), launcher.lastResult,smallStyle);
            GUI.DrawTexture(new Rect(22, h - (showHelp ? 144 : 50), 620, showHelp ? 122 : 28), panel);
            float top = h - (showHelp ? 132 : 45);
            GUI.Label(new Rect(38, top, 590, 25), "W/S 前后    A/D 转向    Q/E 横移    Shift 加速    Space 刹车", textStyle);
            if (showHelp)
            {
                GUI.Label(new Rect(38, top + 28, 590, 25), "Tab 切换手臂    I/K 伸缩    J/L 左右    U/O 升降    G 夹取/松开", textStyle);
                GUI.Label(new Rect(38, top + 56, 590, 25), "1/2/3/4/5 切换视角    右键拖动环视    滚轮缩放    Home 收臂", textStyle);
                GUI.Label(new Rect(38, top + 84, 590, 23), "F2 换车    R 复位    Esc 暂停    H 帮助    F4 隐藏界面    F12 截图    V 视觉接口", smallStyle);
            }
            if (Time.unscaledTime < noticeUntil) GUI.Label(new Rect(38, h - 182, w - 60, 27), notice, textStyle);
            if (paused) GUI.Label(new Rect(w / 2 - 95, h / 2 - 16, 230, 35), "已暂停 · Esc 继续", titleStyle);
            if (view < 2)
            {
                Vector3 p = viewCamera.WorldToScreenPoint(robot.transform.TransformPoint(arm.targetLocal));
                if (p.z > 0)
                {
                    GUI.color = new Color(.1f, .8f, 1, .85f);
                    GUI.Label(new Rect(p.x / scale - 8, (Screen.height - p.y) / scale - 13, 30, 30), "+", titleStyle);
                    GUI.color = Color.white;
                }
            }
        }
    }
}
