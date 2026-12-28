using CardboardXR.Tracking;
if (args.Contains("--infinity-wrap")) {
    var g = new GyroDriftEstimator();
    g.AddSample(1,0,new Vector3d(0,1,0));
    g.AddSample(2,double.PositiveInfinity,new Vector3d(0,1,0));
    g.AddSample(3,1e300,new Vector3d(0,1,0));
    Console.WriteLine("Infinite and huge finite headings returned without hanging");
    return 0;
}
var tests = new (string, Action)[] {
    ("zero direction rotation is identity",()=>{
        var r=Rotation.RotateInto(Vector3d.Zero,new Vector3d(1,2,3));Check(r.w==1 && r.x==0 && r.y==0 && r.z==0);
    }),
    ("zero gravity does not initialize fusion",()=>{
        var f=new SensorFusionEkf();f.ProcessAccelerometerSample(S(1,Vector3d.Zero));Check(!f.IsAlignedWithGravity);
        f.ProcessAccelerometerSample(S(2,G()));Check(f.IsAlignedWithGravity && Valid(f.SensorFromStart));
    }),
    ("nonfinite accelerometer cannot initialize fusion",()=>{
        var f=new SensorFusionEkf();f.ProcessAccelerometerSample(S(1,Bad()));Check(!f.IsAlignedWithGravity);
        f.ProcessAccelerometerSample(S(2,G()));Check(f.IsAlignedWithGravity && Valid(f.SensorFromStart));
    }),
    ("nonfinite gyro cannot corrupt established fusion",()=>{
        var f=new SensorFusionEkf();f.ProcessAccelerometerSample(S(1,G())); f.ProcessGyroscopeSample(S(10000000, new(0,0,1)));f.ProcessGyroscopeSample(S(20000000,Bad()));f.ProcessGyroscopeSample(S(30000000,new(0,0,1)));
        Check(Valid(f.SensorFromStart));Check(Valid(f.PredictRotation(40000000)));
    }),
    ("nonfinite accel cannot corrupt established fusion",()=>{
        var f=new SensorFusionEkf();f.ProcessAccelerometerSample(S(1,G()));f.ProcessAccelerometerSample(S(10000000,Bad()));f.ProcessAccelerometerSample(S(20000000,G()));Check(Valid(f.SensorFromStart));
    }),
    ("invalid position before initialization fails closed",()=>{
        var f=new PositionFilter();Check(!f.AddPosition(1,Bad()));Check(!f.IsInitialized);Check(f.AddPosition(2,Vector3d.Zero));Check(Finite(f.PredictPosition(2)));
    }),
    ("nonfinite acceleration cannot poison position",()=>{
        var f=new PositionFilter();f.AddPosition(1000000000,Vector3d.Zero);f.AddAcceleration(1000000000,Bad());f.AddAcceleration(1010000000,Vector3d.Zero);Check(Finite(f.PredictPosition(1020000000)));
    }),
    ("invalid relocate preserves position",()=>{
        var f=new PositionFilter();f.AddPosition(1,new Vector3d(1,2,3));f.Relocate(2,Bad());var p=f.PredictPosition(2);Check(Finite(p)&&Math.Abs(p.x-1)<1e-9);
    }),
    ("nonfinite yaw samples cannot initialize aligner",()=>{
        var y=new YawAligner();for(int i=0;i<3;i++) y.AddSample(i+1,Rotation.FromQuaternion(double.NaN,0,0,1),Rotation.Identity);Check(!y.IsInitialized);
        for(int i=0;i<3;i++) y.AddSample(i+4,Rotation.FromAxisAndAngle(new(0,1,0),.2),Rotation.Identity);Check(y.IsInitialized&&Math.Abs(y.YawRadians-.2)<1e-9);
    }),
    ("nonfinite heading does not poison drift estimate",()=>{
        var g=new GyroDriftEstimator(.05);g.AddSample(1000000000,double.NaN,new(0,1,0));g.AddSample(1060000000,.01,new(0,1,0));g.AddSample(1120000000,.02,new(0,1,0));Check(double.IsFinite(g.LastDriftRate)&&Finite(g.Bias));
    }),
    ("nonfinite lowpass sample ignored",()=>{
        var f=new LowpassFilter(1);f.AddSample(new(1,0,0),100);f.AddSample(Bad(),100000100);Check(Finite(f.FilteredData));
    }),
    ("out-of-order lowpass timestamp does not rewind filter",()=>{
        var f=new LowpassFilter(1);f.AddSample(new(1,0,0),100000000);f.AddSample(new(2,0,0),200000000);f.AddSample(new(3,0,0),150000000);Check(f.MostRecentTimestampNs==200000000);
    }),
    ("valid constant yaw synthetic trace",()=>{
        var f=new SensorFusionEkf();for(long t=1000000000;t<=2000000000;t+=5000000){if((t-1000000000)%10000000==0)f.ProcessAccelerometerSample(S(t,G()));f.ProcessGyroscopeSample(S(t,new(0,0,1)));}
        var x=f.SensorFromStart.Inverse*new Vector3d(1,0,0);Check(Math.Abs(Math.Cos(1)-x.x)<.02&&Math.Abs(Math.Sin(1)-x.y)<.02);
    }),
    ("valid position synthetic trace",()=>{
        var f=new PositionFilter();f.AddPosition(1000000000,Vector3d.Zero);for(long t=1000000000;t<=2000000000;t+=10000000)f.AddAcceleration(t,new(1,0,0));
        Check(Math.Abs(f.PredictPosition(2000000000).x-.5)<1e-9&&Math.Abs(f.Velocity.x-1)<1e-9);
    }),
    ("120s synthetic gyro trace survives invalid samples",()=>{
        var f=new SensorFusionEkf();
        var start=1000000000L;
        for(int i=0;i<=24000;i++){
            long t=start+i*5000000L;
            if(i%2==0) f.ProcessAccelerometerSample(S(t,i%1009==0 && i>0 ? Bad():G()));
            f.ProcessGyroscopeSample(S(t,i%17==0 && i>0 ? Bad():new Vector3d(0,0,.5)));
            Check(Valid(f.SensorFromStart));
        }
        var x=f.SensorFromStart.Inverse*new Vector3d(1,0,0);
        Check(Math.Abs(Math.Cos(60)-x.x)<.025 && Math.Abs(Math.Sin(60)-x.y)<.025);
    }),
    ("60s synthetic delayed position fixes survive invalid samples",()=>{
        var f=new PositionFilter();long start=1000000000;
        f.AddPosition(start,Vector3d.Zero);
        for(int i=1;i<=12000;i++){
            long t=start+i*5000000L;
            f.AddAcceleration(t,i%17==0?Bad():Vector3d.Zero);
            if(i>20 && i%7==0) {
                var precisionFix=f.AddPosition(t-60000000,i%49==0?Bad():Vector3d.Zero);
                if(i%49==0) Check(!precisionFix);
            }
            Check(Finite(f.PredictPosition(t)));
        }
        Check(f.PredictPosition(start+60000000000L).Length<1e-9);
    }),
    ("valid heading crossing pi keeps drift estimate",()=>{
        var f=new GyroDriftEstimator(.5);
        for(long t=1000000000;t<=4000000000;t+=10000000)f.AddSample(t,Math.PI-.005+(t-1000000000)*1e-9*.004,new(0,1,0));
        Check(f.Updates>0&&Finite(f.Bias)&&Math.Abs(f.LastDriftRate-.004)<1e-8);
    }),
    ("valid heading drift remains bounded",()=>{
        var f=new GyroDriftEstimator(.5);for(long t=1000000000;t<=4000000000;t+=10000000)f.AddSample(t,(t-1000000000)*1e-9*.001,new(0,1,0));Check(f.Updates>0&&Finite(f.Bias)&&Math.Abs(f.LastDriftRate-.001)<1e-8);
    }),
};
var fails=0;foreach(var (name,run) in tests){try{run();Console.WriteLine("PASS "+name);}catch(Exception e){fails++;Console.WriteLine("FAIL "+name+" — "+e.GetType().Name);}}
Console.WriteLine($"Pure tracking acceptance {tests.Length-fails}/{tests.Length}");return fails==0?0:1;
static void Check(bool ok){if(!ok)throw new InvalidOperationException("assertion failed");}
static Vector3d G()=>new(0,0,9.80665);
static Vector3d Bad()=>new(double.NaN,0,0);
static SensorSample S(long t,Vector3d v)=>new(t,t,v);
static bool Finite(Vector3d v)=>double.IsFinite(v.x)&&double.IsFinite(v.y)&&double.IsFinite(v.z);
static bool Valid(Rotation r)=>double.IsFinite(r.x)&&double.IsFinite(r.y)&&double.IsFinite(r.z)&&double.IsFinite(r.w)&&Math.Abs(r.x*r.x+r.y*r.y+r.z*r.z+r.w*r.w-1)<1e-10;
