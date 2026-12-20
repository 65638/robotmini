using System;
using UnityEngine;
using UnityEngine.Rendering.Universal;

namespace RoboMini
{
    [DisallowMultipleComponent, RequireComponent(typeof(Camera))]
    public sealed class IndustrialCamera : MonoBehaviour
    {
        public const int NativeWidth = 1440, NativeHeight = 1080;
        public const float PixelPitchMm = .00345f, FocalLengthMm = 6f, MaxSensorFps = 249.1f;
        public const string CameraModel = "Hikrobot MV-CS016-10UC";
        public const string LensModel = "ZLKC VM0620MP5";

        [Serializable]
        public sealed class Calibration
        {
            public int width = NativeWidth, height = NativeHeight;
            // OpenCV coordinates: integer pixel centres, origin at the top left.
            public float[] K = { FocalLengthMm / PixelPitchMm, 0, 719.5f, 0, FocalLengthMm / PixelPitchMm, 539.5f, 0, 0, 1 };
            public float[] D = new float[5]; // k1, k2, p1, p2, k3
            public bool isMeasured;
            public string source = "Nominal 6 mm / 3.45 um geometry; per-unit calibration not supplied";

            public void Validate()
            {
                if (width <= 0 || height <= 0 || (long)width * NativeHeight != (long)height * NativeWidth)
                    throw new ArgumentException("Calibration must describe the full 4:3 sensor, without cropping.");
                if (K == null || K.Length != 9 || D == null || D.Length != 5)
                    throw new ArgumentException("Calibration requires row-major K[9] and OpenCV D[5] (k1,k2,p1,p2,k3).");
                foreach (float value in K) if (!float.IsFinite(value)) throw new ArgumentException("K contains a non-finite value.");
                foreach (float value in D) if (!float.IsFinite(value)) throw new ArgumentException("D contains a non-finite value.");
                if (K[0] <= 0 || K[4] <= 0 || K[1] != 0 || K[3] != 0 || K[6] != 0 || K[7] != 0 || K[8] != 1)
                    throw new ArgumentException("K must be a conventional OpenCV zero-skew camera matrix with positive fx and fy.");
            }
        }

        public Calibration config = new Calibration();
        [Min(1)] public int downsample = 1;
        public bool distortionEnabled;
        [Tooltip("Assign the saved CameraDistortion material so its shader is retained in player builds.")]
        public Material distortionMaterial;

        public int Width { get { ValidateDownsample(); return config.width / downsample; } }
        public int Height { get { ValidateDownsample(); return config.height / downsample; } }
        public bool DistortionApplied
        {
            get
            {
                if (!distortionEnabled) return false;
                config.Validate();
                foreach (float coefficient in config.D) if (coefficient != 0) return true;
                return false;
            }
        }

        void OnEnable() => Apply(GetComponent<Camera>());

        void ValidateDownsample()
        {
            config.Validate();
            if (downsample < 1 || config.width % downsample != 0 || config.height % downsample != 0)
                throw new ArgumentException("Downsample must divide both calibration dimensions exactly.");
        }

        public float[] K(int width, int height) => ScaleK(config, width, height);
        public float[] K() => K(Width, Height);

        // Report coefficients that match the delivered image, including rectified output.
        public float[] D() => DistortionApplied ? (float[])config.D.Clone() : new float[5];

        public static float[] ScaleK(Calibration calibration, int width, int height)
        {
            calibration.Validate();
            if (width <= 0 || height <= 0 || (long)width * calibration.height != (long)height * calibration.width)
                throw new ArgumentException("Output dimensions must preserve the calibration aspect ratio.");
            float sx = (float)width / calibration.width, sy = (float)height / calibration.height;
            return new[] { calibration.K[0] * sx, 0, (calibration.K[2] + .5f) * sx - .5f,
                0, calibration.K[4] * sy, (calibration.K[5] + .5f) * sy - .5f, 0, 0, 1 };
        }

        public Matrix4x4 Projection(int width, int height, float near, float far) =>
            CreateProjection(config, width, height, near, far);

        // Unity view space looks along -z. Camera optical coordinates look along +z, with y down.
        // Keep the matrix in Unity's canonical projection convention; Unity converts it for the GPU.
        public static Matrix4x4 CreateProjection(Calibration calibration, int width, int height, float near, float far)
        {
            if (!float.IsFinite(near) || !float.IsFinite(far) || near <= 0 || far <= near)
                throw new ArgumentException("Clipping planes must satisfy 0 < near < far.");
            float[] k = ScaleK(calibration, width, height);
            var projection = new Matrix4x4();
            projection.m00 = 2 * k[0] / width;
            projection.m02 = 1 - 2 * (k[2] + .5f) / width;
            projection.m11 = 2 * k[4] / height;
            projection.m12 = 2 * (k[5] + .5f) / height - 1;
            projection.m22 = -(far + near) / (far - near);
            projection.m23 = -2 * far * near / (far - near);
            projection.m32 = -1;
            return projection;
        }

        public void Apply(Camera cam) => Apply(cam, Width, Height);

        public void Apply(Camera cam, int width, int height)
        {
            if (!cam) throw new ArgumentNullException(nameof(cam));
            Matrix4x4 projection = Projection(width, height, cam.nearClipPlane, cam.farClipPlane);
            cam.usePhysicalProperties = true;
            cam.sensorSize = new Vector2(NativeWidth * PixelPitchMm, NativeHeight * PixelPitchMm);
            cam.focalLength = FocalLengthMm;
            cam.aperture = 2f;
            cam.lensShift = Vector2.zero;
            cam.gateFit = Camera.GateFitMode.None;
            cam.aspect = (float)width / height;
            cam.rect = new Rect(0, 0, 1, 1);
            cam.allowHDR = false;
            cam.allowMSAA = false;
            var additional = cam.GetUniversalAdditionalCameraData();
            additional.renderPostProcessing = false;
            additional.antialiasing = AntialiasingMode.None;
            cam.projectionMatrix = projection;
        }

        public static Vector2 ProjectOptical(Calibration calibration, Vector3 point, int width, int height, bool distort)
        {
            float[] k = ScaleK(calibration, width, height);
            if (!float.IsFinite(point.x) || !float.IsFinite(point.y) || !float.IsFinite(point.z) || point.z <= 0)
                throw new ArgumentException("Optical point must be finite and in front of the camera.");
            float x = point.x / point.z, y = point.y / point.z;
            if (distort)
            {
                float[] d = calibration.D;
                float r2 = x * x + y * y;
                float radial = 1 + d[0] * r2 + d[1] * r2 * r2 + d[4] * r2 * r2 * r2;
                float xd = x * radial + 2 * d[2] * x * y + d[3] * (r2 + 2 * x * x);
                y = y * radial + d[2] * (r2 + 2 * y * y) + 2 * d[3] * x * y;
                x = xd;
            }
            return new Vector2(k[0] * x + k[2], k[4] * y + k[5]);
        }

        // Call after the sensor render and before readback. Source and destination must be different RTs.
        public void Process(RenderTexture source, RenderTexture destination)
        {
            if (!source || !destination || source == destination)
                throw new ArgumentException("Camera processing requires separate source and destination render textures.");
            if (source.width != destination.width || source.height != destination.height)
                throw new ArgumentException("Camera processing textures must have identical dimensions.");
            float[] k = K(source.width, source.height);
            if (!DistortionApplied) { Graphics.Blit(source, destination); return; }
            if (!distortionMaterial || !distortionMaterial.shader || !distortionMaterial.shader.isSupported)
                throw new InvalidOperationException("Assign a supported CameraDistortion material before enabling distortion.");
            distortionMaterial.SetVector("_Intrinsics", new Vector4(k[0], k[4], k[2], k[5]));
            distortionMaterial.SetVector("_ImageSize", new Vector4(source.width, source.height, 1f / source.width, 1f / source.height));
            distortionMaterial.SetVector("_Distortion", new Vector4(config.D[0], config.D[1], config.D[2], config.D[3]));
            distortionMaterial.SetFloat("_K3", config.D[4]);
            Graphics.Blit(source, destination, distortionMaterial, 0);
        }

        [Serializable]
        sealed class CalibrationJson
        {
            public int width = 0, height = 0;
            public float[] K = null, D = null;
            public bool isMeasured = false;
            public string source = null;
        }

        public void ImportCalibrationJson(string json)
        {
            if (string.IsNullOrWhiteSpace(json)) throw new ArgumentException("Calibration JSON is empty.");
            var value = JsonUtility.FromJson<CalibrationJson>(json);
            if (value == null) throw new ArgumentException("Calibration JSON is invalid.");
            var calibration = new Calibration { width = value.width, height = value.height,
                K = value.K, D = value.D, isMeasured = value.isMeasured, source = value.source };
            calibration.Validate();
            if (downsample < 1 || calibration.width % downsample != 0 || calibration.height % downsample != 0)
                throw new ArgumentException("Imported calibration dimensions are incompatible with the selected downsample.");
            config = calibration;
            var cam = GetComponent<Camera>();
            if (cam) Apply(cam);
        }

        public string ExportCalibrationJson()
        {
            config.Validate();
            return JsonUtility.ToJson(config, true);
        }
    }
}
