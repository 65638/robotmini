using System;
using System.Collections;
using System.IO;
using System.Linq;
using System.Reflection;
using UnityEngine;

namespace RoboMini
{
    public static class PlatformRecording
    {
        [Serializable] public class Request
        {
            public string reset;
            public bool quit, fire, setYaw, setPitch;
            public float yaw, pitch, speed;
            public int balls;
            public int pending;
            public int[] lights;
            public float big_a,big_omega;
        }
        [Serializable] public class Snapshot {
            public float time,yaw,pitch,speed;
            public int ammo,fired,hits,score;
            public string mode,last_result,error;
            public bool complete;
            public LauncherSimulation.Shot[] shots;
            public float[] camera,pivot,muzzle,forward,right,up;
        }
        static float[] V(Vector3 v) => new[] { v.x, v.y, v.z };
        public static IEnumerator Run(ArenaDriver driver)
        {
            for (int n = 0; n < 5; n++) yield return null;
            var launcher = driver.launcher;
            var bank = launcher.OwnBank;
            var cam = driver.viewCamera;
            driver.hideHud=true;
            driver.enabled=false;
            launcher.enabled=false;
            driver.paused=false;
            launcher.ResetTraining();
            // External lockstep scheduling. The stock launcher advances the bank,
            // transforms, shots, collision checks and scoring once per tick.
            Time.timeScale=0;
            Time.captureDeltaTime=4*Time.fixedDeltaTime;
            var methods = BindingFlags.Instance | BindingFlags.NonPublic;
            var tick = (Action)Delegate.CreateDelegate(typeof(Action),launcher,typeof(LauncherSimulation).GetMethod("FixedUpdate",methods));
            var center = bank.faces.Aggregate(Vector3.zero, (p, f) => p + f.faceFrame.position) / bank.faces.Length;
            cam.transform.position = launcher.sensorCamera.transform.position;
            cam.transform.LookAt(center - Vector3.up * .025f);
            cam.usePhysicalProperties = false;
            cam.ResetProjectionMatrix();
            cam.aspect = 16f / 9;
            cam.fieldOfView = 33f;
            cam.nearClipPlane = .04f;
            const int w=1280, h=720;
            var rt=new RenderTexture(w,h,24,RenderTextureFormat.ARGB32);
            rt.Create();
            cam.targetTexture=rt;
            cam.enabled=true;
            var pixels=new Texture2D(w,h,TextureFormat.RGB24,false);
            string dir=Environment.GetEnvironmentVariable("ROBOMINI_IPC");
            string cmd=Path.Combine(dir,"cmd.json");
            string answer=Path.Combine(dir,"state.json");
            string jpg=Path.Combine(dir,"frame.jpg");
            var render=new UnityEngine.Rendering.Universal.UniversalRenderPipeline.SingleCameraRequest { destination=rt };
            Debug.Log($"LOCKSTEP fixedDt={Time.fixedDeltaTime} position={cam.transform.position:F5} pivot={launcher.launchPivot:F5} side={bank.side}");
            File.WriteAllText(Path.Combine(dir,"ready"),"ready");
            Application.targetFrameRate=-1;
            QualitySettings.vSyncCount=0;
            var timer=System.Diagnostics.Stopwatch.StartNew();
            while (true)
            {
                if (!File.Exists(cmd))
                {
                    if (timer.Elapsed.TotalSeconds>240) break;
                    System.Threading.Thread.Sleep(1);
                    yield return null;
                    continue;
                }
                timer.Restart();
                Request req;
                try {
                    req=JsonUtility.FromJson<Request>(File.ReadAllText(cmd));
                    File.Delete(cmd);
                } catch (IOException) {
                    System.Threading.Thread.Sleep(2);
                    continue;
                }
                if (req.quit) break;
                string err = "";
                try {
                    if (!string.IsNullOrEmpty(req.reset))
                    {
                        launcher.ResetTraining();
                        bank.SetMode(req.reset);
                    }
                    bank.SyncReferee(req.pending,req.lights,req.big_a,req.big_omega);
                    if (req.balls>0) launcher.AddTrainingAmmo(req.balls);
                    launcher.Aim(req.setYaw?req.yaw:launcher.desiredYaw, req.setPitch?req.pitch:launcher.desiredPitch, req.speed);
                    if (req.fire) launcher.Fire(true);
                }
                catch (Exception e) { err=e.Message; }
                if (string.IsNullOrEmpty(req.reset))
                {
                    for (int i=0;i<4;i++) tick();
                    // Keep the stock 0.22 s observer trail in step with each rendered frame.
                    Time.timeScale=1;
                    yield return null;
                    Time.timeScale=0;
                }
                Physics.SyncTransforms();
                yield return new WaitForEndOfFrame();
                UnityEngine.Rendering.RenderPipeline.SubmitRenderRequest(cam,render);
                var previous=RenderTexture.active;
                RenderTexture.active=rt;
                pixels.ReadPixels(new Rect(0,0,w,h),0,0,false);
                pixels.Apply(false);
                RenderTexture.active=previous;
                File.WriteAllBytes(jpg,pixels.EncodeToJPG(96));
                var t=cam.transform;
                var s=new Snapshot {
                    time=launcher.simulationTime,yaw=launcher.yawDeg,pitch=launcher.pitchDeg,speed=launcher.exitSpeed,
                    ammo=launcher.Ammo,fired=launcher.fired,hits=bank.round.hits,score=bank.score,mode=bank.round.mode,complete=bank.round.Complete,
                    shots=launcher.results.ToArray(),last_result=launcher.lastResult,error=err,
                    camera=V(t.position),pivot=V(launcher.launchPivot),muzzle=V(launcher.muzzle.position),forward=V(t.forward),right=V(t.right),up=V(t.up)
                };
                File.WriteAllText(answer+".tmp",JsonUtility.ToJson(s));
                File.Move(answer+".tmp",answer);
                yield return null;
            }
            Application.Quit();
        }
    }
}
