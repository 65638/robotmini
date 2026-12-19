using System;
using System.IO;
using System.Text;
using System.Net;
using System.Threading;
using System.Collections;
using System.Collections.Generic;
using System.Collections.Concurrent;
using UnityEngine;
using UnityEngine.InputSystem;

namespace RoboMini
{
    public sealed class VisionBridge : MonoBehaviour
    {
        public ArenaDriver driver;
        public float requestedCaptureFps = 20;
        HttpListener listener;
        Thread worker;
        Coroutine capture;
        readonly ConcurrentQueue<Job> commands = new ConcurrentQueue<Job>();
        Dictionary<string, Stream> streams = new Dictionary<string, Stream>();
        volatile string shotsJson = "{\"shots\":[]}", truthJson = "{}", launcherJson = "{}";
        public bool Running => listener != null && listener.IsListening;
        sealed class Snapshot { public string state, frame, calibration; public byte[] rgb; }
        sealed class Stream
        {
            public Camera camera;
            public IndustrialCamera model;
            public RenderTexture raw, output;
            public Texture2D cpu;
            public volatile Snapshot sample;
            public float lastCapture;
            public int version, renderVersion;
        }
        sealed class Job
        {
            public string path, body, camera;
            public readonly ManualResetEventSlim done = new ManualResetEventSlim();
            public Reply reply;
            public int status; // 0 queued, 1 executing, 2 completed, 3 cancelled
        }
        sealed class Reply { public int code = 200; public string json; }
        [Serializable] public class Control { public float forward, strafe, turn; }
        [Serializable] public class AimCommand { public float yaw_deg=float.NaN, pitch_deg=float.NaN, speed_mps=float.NaN; }
        [Serializable] public class TrainingCommand { public bool reset; public string mode; public int balls; public float effective_width_mm, effective_height_mm; }
        [Serializable] public class CaptureCommand { public float fps = 20; public int downsample = 1; public bool distortion = true; }
        [Serializable] public class JointState { public string name; public float position; }
        [Serializable] public class LauncherState
        {
            public float yaw_deg, pitch_deg, desired_yaw_deg, desired_pitch_deg, speed_mps, base_yaw_deg=-90, muzzle_offset_m=.19f;
            public Vector3 muzzle,pivot;
            public int ammo, authorized, issued, fired, score, hits;
            public string mode, last_result;
            public bool round_complete;
        }
        [Serializable] public class SceneState { public float target_plane_x=.127f,effective_width_m,effective_height_m; public string effective_region_source="training assumption between CAD LED inner ends; replace with official boundary"; }
        [Serializable] public class CameraInfo
        {
            public string model=IndustrialCamera.CameraModel,lens=IndustrialCamera.LensModel,sensor="Sony IMX273",shutter="global",calibration_source;
            public float pixel_pitch_um=3.45f,focal_length_mm=6,aperture_f=2,max_sensor_fps=249.1f,requested_capture_fps,delivered_fps;
            public Vector2 sensor_size_mm=new Vector2(4.968f,3.726f);
            public bool is_measured,distortion_applied;
            public string image_model="RGB pinhole / optional calibrated Brown-Conrady warp; instantaneous global exposure, no sensor noise or exposure blur";
        }
        [Serializable] public class State
        {
            public int frame,width,height;
            public float time,fps;
            public double realtime;
            public string robot,camera,coordinate_system="Unity: x right, y up, z forward. Optical: x right, y down, z forward. metres, seconds, degrees for launcher.";
            public bool paused;
            public Vector3 position;
            public Quaternion rotation;
            public float[] K,D,T_world_camera;
            public JointState[] joints;
            public LauncherState launcher;
            public Ballistics.Parameters physics;
            public SceneState scene;
            public CameraInfo camera_info;
        }
        [Serializable] class ShotList { public LauncherSimulation.Shot[] shots; }
        [Serializable] class TruthFace { public string id,state; public Vector3 center,normal; public Vector2 effective_size; }
        [Serializable] class Truth { public float time; public TruthFace[] targets; public string purpose="evaluation ground truth, not image-only algorithm input"; }
        void Start() { }
        void Update()
        {
            if (ArenaDriver.Pressed(Key.V)) { if (Running) Stop(); else StartServer(); }
            while (commands.TryDequeue(out var job))
            {
                if (Interlocked.CompareExchange(ref job.status,1,0) != 0) { job.done.Set(); continue; }
                try { job.reply = new Reply { json = Execute(job) }; }
                catch (ArgumentException e) { job.reply = Error(400,e.Message); }
                catch (InvalidOperationException e) { job.reply = Error(409,e.Message); }
                catch (Exception e) { Debug.LogException(e); job.reply = Error(500,"internal_error"); }
                Interlocked.Exchange(ref job.status,2); job.done.Set();
            }
            if (Running) PublishEvaluation();
        }
        static Reply Error(int status,string message) => new Reply { code=status,json="{\"error\":\""+Escape(message)+"\"}" };
        static string Escape(string s) => s.Replace("\\","\\\\").Replace("\"","\\\"").Replace("\r"," ").Replace("\n"," ");
        static T Parse<T>(string json,T value) { JsonUtility.FromJsonOverwrite(json,value); return value; }
        Stream GetStream(string id)
        {
            if (!streams.TryGetValue(id,out var stream)) throw new ArgumentException("camera must be launcher or vehicle");
            return stream;
        }
        string Execute(Job job)
        {
            var l=driver.launcher;
            if(job.path=="/control")
            {
                var c=Parse(job.body,new Control());
                if(!float.IsFinite(c.forward)||!float.IsFinite(c.strafe)||!float.IsFinite(c.turn)) throw new ArgumentException("finite drive values required");
                driver.remoteDrive=new Vector3(Mathf.Clamp(c.strafe,-1,1),Mathf.Clamp(c.turn,-1,1),Mathf.Clamp(c.forward,-1,1));
                driver.remoteUntil=Time.unscaledTime+.35f;
                return "{\"accepted\":true}";
            }
            if(job.path=="/launcher/aim")
            {
                var c=Parse(job.body,new AimCommand()); l.Aim(c.yaw_deg,c.pitch_deg,c.speed_mps);
                return "{\"accepted\":true,\"launcher\":"+JsonUtility.ToJson(GetLauncherState())+"}";
            }
            if(job.path=="/launcher/fire")
            {
                var shot=l.Fire(true);
                return "{\"accepted\":true,\"shot_id\":"+shot.id+",\"shot\":"+JsonUtility.ToJson(shot)+"}";
            }
            if(job.path=="/training")
            {
                var c=Parse(job.body,new TrainingCommand());
                if(!string.IsNullOrEmpty(c.mode) && c.mode!="fixed" && c.mode!="random" && c.mode!="small" && c.mode!="large") throw new ArgumentException("invalid target mode");
                if(c.balls<0||c.balls>1000) throw new ArgumentException("balls must be 0..1000");
                bool size=c.effective_width_mm!=0||c.effective_height_mm!=0;
                if(size && (!float.IsFinite(c.effective_width_mm)||!float.IsFinite(c.effective_height_mm)||c.effective_width_mm<10||c.effective_height_mm<10||c.effective_width_mm>150||c.effective_height_mm>150)) throw new ArgumentException("effective dimensions must be 10..150 mm");
                if(c.reset) l.ResetTraining();
                if(!string.IsNullOrEmpty(c.mode)) l.OwnBank.SetMode(c.mode);
                if(c.balls>0) l.AddTrainingAmmo(c.balls);
                if(size) foreach(var bank in l.banks) foreach(var face in bank.faces) face.effectiveSize=new Vector2(c.effective_width_mm,c.effective_height_mm)*.001f;
                return "{\"accepted\":true,\"training\":true,\"launcher\":"+JsonUtility.ToJson(GetLauncherState())+"}";
            }
            if(job.path=="/environment")
            {
                var p=JsonUtility.FromJson<Ballistics.Parameters>(JsonUtility.ToJson(l.air)); Parse(job.body,p); p.Validate();
                if(p.massKg<.001f||p.massKg>.01f||p.diameterMeters<.02f||p.diameterMeters>.06f||p.airDensity>2||p.dragCoefficient>2||p.windVelocity.magnitude>30||p.gravity.magnitude>20||p.maxStepSeconds<.0005f||p.maxStepSeconds>.002f)
                    throw new ArgumentException("outside training ball/environment ranges; see API documentation");
                l.air=p; return "{\"accepted\":true,\"applies_to\":\"new_shots\",\"physics\":"+JsonUtility.ToJson(p)+"}";
            }
            if(job.path=="/calibration")
            {
                var s=GetStream(job.camera); s.model.ImportCalibrationJson(job.body); s.model.distortionEnabled=true; Resize(s);
                return s.model.ExportCalibrationJson();
            }
            if(job.path=="/capture")
            {
                var c=Parse(job.body,new CaptureCommand());
                var s=GetStream(job.camera);
                if(!float.IsFinite(c.fps)||c.fps<1||c.fps>IndustrialCamera.MaxSensorFps||c.downsample<1||c.downsample>4||s.model.config.width%c.downsample!=0||s.model.config.height%c.downsample!=0)
                    throw new ArgumentException("fps must be 1..249.1; downsample must be 1..4 and divide dimensions");
                s.model.downsample=c.downsample; s.model.distortionEnabled=c.distortion;
                requestedCaptureFps=c.fps; Resize(s); return "{\"accepted\":true}";
            }
            throw new ArgumentException("unknown endpoint");
        }
        public void StartServer()
        {
            if(Running) return;
            try
            {
                listener=new HttpListener(); listener.Prefixes.Add("http://127.0.0.1:8770/"); listener.Start();
                streams=new Dictionary<string, Stream>(); AddStream("launcher",driver.launcher.sensorCamera); AddStream("vehicle",driver.sensorCamera);
                capture=StartCoroutine(CaptureFrames());
                var activeListener=listener; var activeStreams=streams;
                worker=new Thread(()=>Serve(activeListener,activeStreams)){IsBackground=true,Name="RoboMini vision API"}; worker.Start();
                driver.Notify("算法接口：127.0.0.1:8770  ·  4 海康相机  ·  Enter 发球");
            }
            catch(Exception e) { Stop(); driver.Notify("接口启动失败："+e.Message); Debug.LogWarning(e.Message); }
        }
        void AddStream(string name,Camera camera)
        {
            var s=new Stream{camera=camera,model=camera.GetComponent<IndustrialCamera>()}; streams.Add(name,s); Resize(s);
        }
        void Resize(Stream s)
        {
            int w=s.model.Width,h=s.model.Height;
            s.version++;
            s.camera.enabled=false; s.camera.targetTexture=null;
            if(s.raw){s.raw.Release();Destroy(s.raw);} if(s.output){s.output.Release();Destroy(s.output);} if(s.cpu)Destroy(s.cpu);
            s.raw=new RenderTexture(w,h,24,RenderTextureFormat.ARGB32);s.raw.Create();
            s.output=new RenderTexture(w,h,0,RenderTextureFormat.ARGB32);s.output.Create();
            s.cpu=new Texture2D(w,h,TextureFormat.RGB24,false);
            s.model.Apply(s.camera);s.camera.targetTexture=s.raw;s.sample=null;
        }
        public Texture GetPreview(string name) => streams.TryGetValue(name,out var s) && s.sample!=null ? s.output : null;
        IEnumerator CaptureFrames()
        {
            var end=new WaitForEndOfFrame();
            while(Running)
            {
                float start=Time.realtimeSinceStartup;
                foreach(var s in streams.Values){s.renderVersion=s.version;s.camera.enabled=true;}
                yield return end;
                foreach(var item in streams)
                {
                    var s=item.Value;
                    if(s.renderVersion!=s.version){s.camera.enabled=false;continue;}
                    s.model.Process(s.raw,s.output);
                    var prev=RenderTexture.active;RenderTexture.active=s.output;
                    s.cpu.ReadPixels(new Rect(0,0,s.model.Width,s.model.Height),0,0,false);s.cpu.Apply(false);RenderTexture.active=prev;
                    byte[] jpg=s.cpu.EncodeToJPG(92);
                    float delivered=s.lastCapture>0?1/(start-s.lastCapture):0;s.lastCapture=start;
                    string state=JsonUtility.ToJson(GetState(item.Key,s,delivered));
                    s.sample=new Snapshot{state=state,rgb=jpg,calibration=s.model.ExportCalibrationJson(),frame="{\"state\":"+state+",\"rgb_jpeg_base64\":\""+Convert.ToBase64String(jpg)+"\"}"};
                    s.camera.enabled=false;
                }
                float wait=1/requestedCaptureFps-(Time.realtimeSinceStartup-start);
                if(wait>0)yield return new WaitForSecondsRealtime(wait); else yield return null;
            }
        }
        LauncherState GetLauncherState()
        {
            var l=driver.launcher;
            return new LauncherState { yaw_deg=l.yawDeg,pitch_deg=l.pitchDeg,desired_yaw_deg=l.desiredYaw,desired_pitch_deg=l.desiredPitch,
                speed_mps=l.exitSpeed,muzzle=l.muzzle.position,pivot=l.pitchPivot.position,ammo=l.Ammo,authorized=l.authorized,issued=l.issued,fired=l.fired,
                score=l.OwnBank.score,mode=l.OwnBank.round.mode,hits=l.OwnBank.round.hits,round_complete=l.OwnBank.round.Complete,last_result=l.lastResult};
        }
        State GetState(string id,Stream s,float delivered)
        {
            var matrix=s.camera.transform.localToWorldMatrix*Matrix4x4.Scale(new Vector3(1,-1,1));float[] values=new float[16];
            for(int row=0;row<4;row++)for(int col=0;col<4;col++)values[row*4+col]=matrix[row,col];
            var joints=new JointState[driver.robot.joints.Count];int i=0;
            foreach(var j in driver.robot.joints)joints[i++]=new JointState{name=j.Key,position=j.Value.angle};
            var size=driver.launcher.OwnBank.faces[0].effectiveSize;
            return new State{frame=Time.frameCount,width=s.model.Width,height=s.model.Height,time=driver.launcher.simulationTime,realtime=Time.realtimeSinceStartupAsDouble,
                fps=driver.fps,camera=id,paused=driver.paused,robot=driver.robot.singleArm?"OpenMANIPULATOR-X":"OpenArm v2 dual",
                position=driver.body.position,rotation=driver.body.rotation,K=s.model.K(),D=s.model.D(),T_world_camera=values,joints=joints,
                launcher=GetLauncherState(),physics=driver.launcher.air,scene=new SceneState{effective_width_m=size.x,effective_height_m=size.y},
                camera_info=new CameraInfo{calibration_source=s.model.config.source,is_measured=s.model.config.isMeasured,distortion_applied=s.model.DistortionApplied,requested_capture_fps=requestedCaptureFps,delivered_fps=delivered}};
        }
        void PublishEvaluation()
        {
            shotsJson=JsonUtility.ToJson(new ShotList{shots=driver.launcher.results.ToArray()});
            launcherJson=JsonUtility.ToJson(GetLauncherState());
            var faces=new List<TruthFace>();
            foreach(var bank in driver.launcher.banks)foreach(var f in bank.faces)
                faces.Add(new TruthFace{id=bank.side+"_"+f.index,center=f.faceFrame.position,normal=f.faceFrame.forward,effective_size=f.effectiveSize,state=bank.round.completed[f.index]?"activated":bank.round.active==f.index?"active":"off"});
            truthJson=JsonUtility.ToJson(new Truth{time=driver.launcher.simulationTime,targets=faces.ToArray()});
        }
        void Serve(HttpListener active,Dictionary<string,Stream> activeStreams)
        {
            while(active.IsListening)
            {
                HttpListenerContext context;
                try{context=active.GetContext();}catch(Exception){break;}
                try
                {
                    var request=context.Request;string path=request.Url.AbsolutePath;
                    string camera=request.QueryString["camera"]??"vehicle";
                    if(path.StartsWith("/launcher/") && (path.EndsWith("frame")||path.EndsWith("rgb.jpg"))) {camera="launcher";path=path.Substring(9);}
                    byte[] body=null;Reply reply=null;
                    if(request.HttpMethod=="GET")
                    {
                        if(path=="/shots")reply=new Reply{json=shotsJson};
                        else if(path=="/truth")reply=new Reply{json=truthJson};
                        else if(path=="/launcher/state")reply=new Reply{json=launcherJson};
                        else if(path=="/frame"||path=="/state"||path=="/rgb.jpg"||path=="/calibration")
                        {
                            if(!activeStreams.TryGetValue(camera,out var stream))reply=Error(400,"camera must be launcher or vehicle");
                            else
                            {
                                var sample=stream.sample;
                                if(sample==null)reply=Error(503,"waiting_for_frame");
                                else if(path=="/rgb.jpg"){body=sample.rgb;context.Response.ContentType="image/jpeg";}
                                else reply=new Reply{json=path=="/frame"?sample.frame:path=="/calibration"?sample.calibration:sample.state};
                            }
                        }
                        else reply=Error(404,"GET /frame?camera=launcher, /state, /rgb.jpg, /calibration, /shots, /truth, /launcher/state");
                    }
                    else if(request.HttpMethod=="POST" && (path=="/control"||path=="/launcher/aim"||path=="/launcher/fire"||path=="/training"||path=="/environment"||path=="/calibration"||path=="/capture"))
                    {
                        if(request.ContentLength64<0||request.ContentLength64>16384)reply=Error(413,"body too large");
                        else
                        {
                            string json;using(var reader=new StreamReader(request.InputStream,Encoding.UTF8))json=reader.ReadToEnd();
                            var job=new Job{path=path,body=string.IsNullOrWhiteSpace(json)?"{}":json,camera=camera};commands.Enqueue(job);
                            if(!job.done.Wait(2500))
                            {
                                if(Interlocked.CompareExchange(ref job.status,3,0)==0)reply=Error(504,"command expired without execution");
                                else {job.done.Wait(500);reply=job.reply??Error(504,"command executing; inspect shot history before retrying");}
                            }
                            else reply=job.reply??Error(503,"server stopped");
                        }
                    }
                    else reply=Error(404,"unknown endpoint or method");
                    if(reply!=null){context.Response.StatusCode=reply.code;context.Response.ContentType="application/json; charset=utf-8";body=Encoding.UTF8.GetBytes(reply.json);}
                    context.Response.Headers["Cache-Control"]="no-store";
                    context.Response.ContentLength64=body.Length;context.Response.OutputStream.Write(body,0,body.Length);
                }
                catch(IOException){}catch(HttpListenerException){}catch(ObjectDisposedException){}
                finally{try{context.Response.Close();}catch(Exception){}}
            }
        }
        public void Stop()
        {
            listener?.Close();listener=null;
            if(capture!=null){StopCoroutine(capture);capture=null;}
            while(commands.TryDequeue(out var job)){Interlocked.CompareExchange(ref job.status,3,0);job.done.Set();}
            foreach(var s in streams.Values)
            {
                if(s.camera){s.camera.enabled=false;s.camera.targetTexture=null;}
                if(s.raw){s.raw.Release();Destroy(s.raw);}if(s.output){s.output.Release();Destroy(s.output);}if(s.cpu)Destroy(s.cpu);
            }
            // Keep the read-only stream dictionary intact until a stopped worker exits.
            driver.remoteUntil=0;
        }
        void OnDestroy()=>Stop();
    }
}
