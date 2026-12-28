using CardboardXR.Stereo;
using CardboardXR.Demos.Video;
using System.Buffers.Binary;
using System.Text.RegularExpressions;

var tests = new (string, Action)[] {
    ("valid viewer protobuf", () => Check(ViewerParamsCodec.TryDecode(Viewer(), out var v) && v.interLensDistance == 0.06f)),
    ("valid unknown length-delimited field before known fields", () => Check(ViewerParamsCodec.TryDecode(new byte[]{0x4a, 2, 0xff, 0xff}.Concat(Viewer()).ToArray(), out _))),
    ("truncated unknown fixed-width field rejected", () => Check(!ViewerParamsCodec.TryDecode(Viewer().Concat(new byte[]{0x4d, 0x01}).ToArray(), out _))),
    ("malformed packed float length rejected", () => Check(!ViewerParamsCodec.TryDecode(Viewer(packedLength: 15), out _))),
    ("nonfinite lens distance rejected", () => Check(!ViewerParamsCodec.TryDecode(Viewer(screen: float.NaN), out _))),
    ("infinite interlens distance rejected", () => Check(!ViewerParamsCodec.TryDecode(Viewer(inter: float.PositiveInfinity), out _))),
    ("nonfinite FOV rejected", () => Check(!ViewerParamsCodec.TryDecode(Viewer(fov: float.NaN), out _))),
    ("invalid FOV rejected", () => Check(!ViewerParamsCodec.TryDecode(Viewer(fov: 90f), out _))),
    ("nonfinite coefficient rejected", () => Check(!ViewerParamsCodec.TryDecode(Viewer(coeff: float.PositiveInfinity), out _))),
    ("negative FOV rejected", () => Check(!ViewerParamsCodec.TryDecode(Viewer(fov: -1), out _))),
    ("invalid vertical alignment rejected", () => Check(!ViewerParamsCodec.TryDecode(Viewer().Concat(new byte[]{0x58, 3}).ToArray(), out _))),
    ("wrapped vertical alignment rejected", () => Check(!ViewerParamsCodec.TryDecode(Viewer().Concat(new byte[]{0x58,0x80,0x80,0x80,0x80,0x10}).ToArray(), out _))),
    ("wrapped primary button rejected", () => Check(!ViewerParamsCodec.TryDecode(Viewer().Concat(new byte[]{0x60,0x80,0x80,0x80,0x80,0x10}).ToArray(), out _))),
    ("invalid field-zero tag rejected", () => Check(!ViewerParamsCodec.TryDecode(Viewer().Concat(new byte[]{0,0}).ToArray(), out _))),
    ("overflow varint rejected", () => Check(!ViewerParamsCodec.TryDecode(Viewer().Concat(new byte[]{0x48,0x80,0x80,0x80,0x80,0x80,0x80,0x80,0x80,0x80,0x02}).ToArray(), out _))),
    ("null binary input rejected", () => Check(!ViewerParamsCodec.TryDecode(null, out _))),
    ("null URL rejected", () => Check(!ViewerParamsCodec.TryDecodeUrl(null, out _))),
    ("valid Cardboard 2015 viewer URL accepted", () => Check(ViewerParamsCodec.TryDecodeUrl("https://google.com/cardboard/cfg?p=CgZHb29nbGUSCUNhcmRib2FyZB0J-SA9JQHegj0qEAAAcEIAAHBCAABwQgAAcEJYADUpXA89OghX8as-YrENP1AAYAM", out var v) && v.model == "Cardboard" && v.leftEyeFieldOfViewAngles.All(a=>a==60f))),
    ("known original viewer URL accepted", () => Check(ViewerParamsCodec.TryDecodeUrl("https://g.co/cardboard", out var v) && v.vendor=="Google, Inc.")),
    ("valid Drive share path accepted", () => Check(DriveLink.TryGetFileId("https://drive.google.com/file/d/TestFileId_123/view", out var id) && id=="TestFileId_123")),
    ("valid Drive query accepted", () => Check(DriveLink.TryGetFileId("https://drive.usercontent.google.com/download?id=TestFileId_123", out var id) && id=="TestFileId_123")),
    ("lookalike Drive domain rejected", () => Check(!DriveLink.TryGetFileId("https://drive.google.com.example.invalid/file/d/TestFileId_123/view", out _))),
    ("Drive URL in foreign query rejected", () => Check(!DriveLink.TryGetFileId("https://example.invalid/?next=https://drive.google.com/file/d/TestFileId_123/view", out _))),
    ("malformed Drive id rejected in query", () => Check(!DriveLink.TryGetFileId("https://drive.google.com/open?id=TestFileId_123!bad", out _))),
    ("Drive fragment not parsed as query", () => Check(!DriveLink.TryGetFileId("https://drive.google.com/open#id=TestFileId_123?x=1&id=OtherFileId123", out _))),
    ("schemeless Drive link remains compatible", () => Check(DriveLink.TryGetFileId("drive.google.com/open?id=TestFileId_123", out var id) && id=="TestFileId_123")),
    ("deterministic malformed parser fuzz", Fuzz),
};
int failures=0;
foreach(var (name, run) in tests) {
    try { run(); Console.WriteLine("PASS " + name); }
    catch(Exception e) { failures++; Console.WriteLine("FAIL " + name + " — " + e.GetType().Name); }
}
Console.WriteLine($"Parser acceptance {tests.Length-failures}/{tests.Length} passed");
return failures == 0 ? 0 : 1;

static void Fuzz() {
    var rng = new Random(82745);
    void TryViewer(byte[] bytes) {
        if (!ViewerParamsCodec.TryDecode(bytes, out var viewer)) return;
        Check(viewer!=null && float.IsFinite(viewer.screenToLensDistance) && viewer.screenToLensDistance>0);
        Check(float.IsFinite(viewer.interLensDistance) && viewer.interLensDistance>0);
        Check(viewer.leftEyeFieldOfViewAngles.Length==4 && viewer.leftEyeFieldOfViewAngles.All(a=>float.IsFinite(a)&&a>0&&a<90));
        Check(viewer.distortionCoefficients.All(float.IsFinite));
    }
    for(int i=0;i<50000;i++) {
        var bytes=new byte[rng.Next(257)]; rng.NextBytes(bytes); TryViewer(bytes);
    }
    var valid=Viewer();
    for(int i=0;i<valid.Length;i++) {
        var copy=(byte[])valid.Clone();
        for(int b=0;b<256;b++) {copy[i]=(byte)b; TryViewer(copy);}
    }
    for (int i=0;i<2000;i++) {
        var text=new string(Enumerable.Range(0,rng.Next(129)).Select(_=>(char)rng.Next(32,127)).ToArray());
        _=ViewerParamsCodec.TryDecodeUrl(text,out _);
        if(DriveLink.TryGetFileId(text,out var id)) Check(Regex.IsMatch(id,"^[A-Za-z0-9_-]{10,}$"));
    }
    Console.WriteLine("  Fuzz: 50,000 random payloads, " + valid.Length*256 + " one-byte valid-payload variants, 2,000 URL strings");
}
static void Check(bool ok) { if (!ok) throw new InvalidOperationException("assertion failed"); }
static byte[] Viewer(float screen=.042f, float inter=.06f, float fov=40f, float coeff=.441f, byte packedLength=16) {
    var p = new List<byte>();
    void AddFloat(float v) { var b=new byte[4]; BinaryPrimitives.WriteInt32LittleEndian(b, BitConverter.SingleToInt32Bits(v)); p.AddRange(b); }
    p.Add(0x1d); AddFloat(screen);
    p.Add(0x25); AddFloat(inter);
    p.Add(0x2a); p.Add(packedLength);
    for(int i=0;i<4;i++) AddFloat(fov);
    p.Add(0x35); AddFloat(.035f);
    p.Add(0x3d); AddFloat(coeff);
    return p.ToArray();
}
