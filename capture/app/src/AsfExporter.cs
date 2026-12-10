using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Text;

namespace Acquire
{
    /// <summary>Builds the on-disk ASF sequence from a completed realtime-point-cloud take.</summary>
    internal static class AsfExporter
    {
        private sealed class ColorRow { public int Frame; public double T; public string File; }
        private sealed class RadarRow { public int Sequence; public double T; public string File; }
        private sealed class LidarRow { public int Sequence; public double First, Last; public string File; }

        public static void Export(string take, CalibrationInstallationConfig installation, Action<string> log)
        {
            string radarIndex=Path.Combine(take,"radar_pointcloud.csv");
            if(!File.Exists(radarIndex)) throw new InvalidDataException("缺少 radar_pointcloud.csv");
            string temp=Path.Combine(take,"asf_export.tmp");
            string output=Path.Combine(take,"asf_export");
            if(Directory.Exists(temp)) throw new IOException("ASF 临时目录已存在："+temp);
            Directory.CreateDirectory(temp); Directory.CreateDirectory(Path.Combine(temp,"rgb"));
            Directory.CreateDirectory(Path.Combine(temp,"radar")); Directory.CreateDirectory(Path.Combine(temp,"lidar"));
            try
            {
                List<ColorRow> colors=ReadColors(Path.Combine(take,"manifest.csv"));
                List<RadarRow> radars=ReadRadars(radarIndex);
                List<LidarRow> lidars=ReadLidars(Path.Combine(take,"lidar_frames.csv"));
                if(colors.Count==0) throw new InvalidDataException("没有 RGB 帧");
                if(radars.Count==0) throw new InvalidDataException("没有完整实时雷达帧");
                List<object> frames=new List<object>(); bool[] used=new bool[colors.Count]; double lastRgb=-1;
                int outputIndex=0;
                foreach(RadarRow radar in radars)
                {
                    int best=-1; double bestDelta=double.MaxValue;
                    for(int i=0;i<colors.Count;i++) if(!used[i]) { double d=Math.Abs(colors[i].T-radar.T); if(d<bestDelta){bestDelta=d;best=i;} }
                    if(best<0 || bestDelta>30.0) continue;
                    ColorRow color=colors[best]; if(color.T<=lastRgb) continue;
                    List<LidarRow> window=new List<LidarRow>();
                    foreach(LidarRow lidar in lidars) if(lidar.Last>=radar.T-1000.0 && lidar.First<=radar.T) window.Add(lidar);
                    if(window.Count==0) continue;
                    used[best]=true; lastRgb=color.T; outputIndex++;
                    string rgbName=outputIndex.ToString("D6",CultureInfo.InvariantCulture)+".png";
                    string radarName=outputIndex.ToString("D6",CultureInfo.InvariantCulture)+".npy";
                    string lidarName=outputIndex.ToString("D6",CultureInfo.InvariantCulture)+".npy";
                    File.Copy(Path.Combine(take,color.File.Replace('/',Path.DirectorySeparatorChar)),Path.Combine(temp,"rgb",rgbName));
                    string radarSource = radar.File.StartsWith("radar/", StringComparison.OrdinalIgnoreCase) ? radar.File.Substring(6) : radar.File;
                    File.Copy(Path.Combine(take,"radar",radarSource.Replace('/',Path.DirectorySeparatorChar)),Path.Combine(temp,"radar",radarName));
                    List<LidarPoint> points=new List<LidarPoint>(); double first=double.MaxValue,last=double.MinValue;
                    foreach(LidarRow row in window){string lidarSource=row.File.StartsWith("lidar/",StringComparison.OrdinalIgnoreCase)?row.File.Substring(6):row.File;LidarBatch batch=LidarBinary.Read(Path.Combine(take,"lidar",lidarSource.Replace('/',Path.DirectorySeparatorChar)));points.AddRange(batch.Points);first=Math.Min(first,row.First);last=Math.Max(last,row.Last);}
                    NpyWriter.WriteLidar(Path.Combine(temp,"lidar",lidarName),points);
                    JsonObject item=new JsonObject(); item.Add("rgb","rgb/"+rgbName); item.Add("lidar","lidar/"+lidarName); item.Add("radar","radar/"+radarName);
                    item.Add("rgb_time_ns",Ns(color.T)); item.Add("lidar_time_ns",Ns((first+last)*0.5)); item.Add("radar_time_ns",Ns(radar.T)); frames.Add(item);
                }
                if(frames.Count==0) throw new InvalidDataException("没有满足 RGB 30 ms 和 LiDAR 1000 ms 窗口的对齐组");
                WriteJson(Path.Combine(temp,"frames.json"),FramesJson(frames));
                WriteJson(Path.Combine(temp,"calibration.json"),Calibration(installation));
                if(Directory.Exists(output)) throw new IOException("ASF 输出目录已存在："+output);
                Directory.Move(temp,output);
                if(log!=null) log("ASF 有效组数："+frames.Count);
            }
            catch { if(Directory.Exists(temp)) try{Directory.Delete(temp,true);}catch{}; throw; }
        }

        private static List<ColorRow> ReadColors(string path){List<ColorRow> r=new List<ColorRow>();if(!File.Exists(path))return r;foreach(string line in File.ReadAllLines(path)){if(line.StartsWith("stream,"))continue;string[] p=line.Split(',');if(p.Length<5||p[0]!="color")continue;double t;int f;if(int.TryParse(p[1],out f)&&double.TryParse(p[2],NumberStyles.Float,CultureInfo.InvariantCulture,out t))r.Add(new ColorRow{Frame=f,T=t,File=p[4]});}r.Sort((a,b)=>a.T.CompareTo(b.T));return r;}
        private static List<RadarRow> ReadRadars(string path){List<RadarRow> r=new List<RadarRow>();foreach(string line in File.ReadAllLines(path)){if(line.StartsWith("sequence,"))continue;string[] p=line.Split(',');if(p.Length<7)continue;int s;double t;if(int.TryParse(p[0],out s)&&double.TryParse(p[4],NumberStyles.Float,CultureInfo.InvariantCulture,out t))r.Add(new RadarRow{Sequence=s,T=t,File=p[6]});}r.Sort((a,b)=>a.T.CompareTo(b.T));return r;}
        private static List<LidarRow> ReadLidars(string path){List<LidarRow> r=new List<LidarRow>();if(!File.Exists(path))return r;foreach(string line in File.ReadAllLines(path)){if(line.StartsWith("batch,"))continue;string[] p=line.Split(',');if(p.Length<8)continue;int s;double a,b;if(int.TryParse(p[0],out s)&&double.TryParse(p[1],NumberStyles.Float,CultureInfo.InvariantCulture,out a)&&double.TryParse(p[2],NumberStyles.Float,CultureInfo.InvariantCulture,out b))r.Add(new LidarRow{Sequence=s,First=a,Last=b,File=p[7]});}return r;}
        private static long Ns(double ms){return (long)Math.Round(ms*1000000.0,MidpointRounding.AwayFromZero);}
        private static void WriteJson(string path,object value){File.WriteAllText(path,MiniJson.Serialize(value),new UTF8Encoding(false));}
        private static JsonObject FramesJson(List<object> frames){JsonObject root=new JsonObject();root.Add("calibration","calibration.json");root.Add("frames",frames);return root;}
        private static JsonObject Calibration(CalibrationInstallationConfig c)
        {
            if(c==null)c=CalibrationInstallationConfig.Load();
            double[] cam=c.CameraOriginInRadarM??new double[]{-0.0093,-0.0063,0.1};
            double[] li=c.LidarOriginInRadarM??new double[]{0,0,-0.145}; double[][] lr=c.LidarToRadarR;
            double[][] er=new double[][]{new double[]{0,1,0,0},new double[]{-1,0,0,0},new double[]{0,0,1,0},new double[]{0,0,0,1}};
            double[][] el=new double[][]{new double[]{lr[1][0],lr[1][1],lr[1][2],0},new double[]{-lr[0][0],-lr[0][1],-lr[0][2],0},new double[]{lr[2][0],lr[2][1],lr[2][2],0},new double[]{0,0,0,1}};
            el[0][3]=li[1];el[1][3]=-li[0];el[2][3]=li[2];
            JsonObject root=new JsonObject();root.Add("rgb_image_size_wh",new int[]{640,480});root.Add("rgb_intrinsics",new double[][]{new double[]{591.022803,0,325.667193},new double[]{0,592.270616,250.123026},new double[]{0,0,1}});root.Add("rgb_distortion",new double[]{0.0303959525,0.372506518,0,0,0});root.Add("ground_z_m",-1.15);root.Add("ego_from_lidar",el);root.Add("ego_from_radar",er);root.Add("rgb_from_ego",new double[][]{new double[]{0,-1,0,-cam[0]},new double[]{0,0,-1,cam[2]},new double[]{1,0,0,-cam[1]},new double[]{0,0,0,1}});return root;
        }
    }
}
