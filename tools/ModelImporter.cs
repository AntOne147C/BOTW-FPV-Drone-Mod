// Turns a GLB into the light .mesh the mod draws: removes what is never seen, simplifies the rest,
// gives each triangle the average colour of its texture. Used by import-models.ps1.
using System;
using System.Collections;
using System.Collections.Generic;
using System.Drawing;
using System.Drawing.Imaging;
using System.IO;
using System.Linq;
using System.Runtime.InteropServices;
using System.Text;
using System.Threading.Tasks;
using System.Web.Script.Serialization;

public struct V3 {
    public double X, Y, Z;
    public V3(double x, double y, double z) { X = x; Y = y; Z = z; }
    public static V3 operator +(V3 a, V3 b) { return new V3(a.X + b.X, a.Y + b.Y, a.Z + b.Z); }
    public static V3 operator -(V3 a, V3 b) { return new V3(a.X - b.X, a.Y - b.Y, a.Z - b.Z); }
    public static V3 operator *(V3 a, double k) { return new V3(a.X * k, a.Y * k, a.Z * k); }
    public static double Dot(V3 a, V3 b) { return a.X * b.X + a.Y * b.Y + a.Z * b.Z; }
    public static V3 Cross(V3 a, V3 b) { return new V3(a.Y * b.Z - a.Z * b.Y, a.Z * b.X - a.X * b.Z, a.X * b.Y - a.Y * b.X); }
    public double Length { get { return Math.Sqrt(Dot(this, this)); } }
    public V3 Unit { get { double l = Length; return l > 1e-30 ? this * (1 / l) : new V3(0, 1, 0); } }
}

public class Tri {
    public int A, B, C;      // points
    public int Part, Island; // Part = one piece of the file, Island = what is connected
    public int Prop = -1;
    public bool Blade;       // spins too fast to be seen well
    public V3 Color;         // sRGB, 0..1
    public double Shine;
}

public class Island {
    public int Id, Part, Count, Prop = -1;
    public bool Removed, Blade;
    public string Name;
    public V3 Low = new V3(1e30, 1e30, 1e30), High = new V3(-1e30, -1e30, -1e30);
    public V3 Middle { get { return (Low + High) * 0.5; } }
    public V3 Size { get { return High - Low; } }
}

public class ModelImporter {
    public List<V3> Points = new List<V3>();
    public List<Tri> Tris = new List<Tri>();
    public List<Island> Islands = new List<Island>();
    public List<V3> PropCentres = new List<V3>();
    public string Credit;
    public static bool Holes; // the texture was left empty in places. They are black: call FillHoles() once placed

    static Dictionary<string, object> Obj(object o) { return (Dictionary<string, object>)o; }
    static object Get(object o, string key) { object v; return o != null && Obj(o).TryGetValue(key, out v) ? v : null; }
    static int Int(object o, int other) { return o == null ? other : Convert.ToInt32(o); }
    static double Num(object o, double other) { return o == null ? other : Convert.ToDouble(o); }
    static double[] Nums(object o, params double[] other) { return o == null ? other : ((IEnumerable)o).Cast<object>().Select(Convert.ToDouble).ToArray(); }

    // The file

    byte[] m_bin;
    Dictionary<string, object> m_gltf;
    readonly Dictionary<int, int[]> m_pictures = new Dictionary<int, int[]>(); // width, height, then pixels

    object At(string list, int i) { return ((IList)m_gltf[list])[i]; }

    double[] Read(int accessor, out int width) {
        object a = At("accessors", accessor), view = At("bufferViews", Int(Get(a, "bufferView"), 0));
        if (Get(a, "sparse") != null) throw new Exception("sparse accessors are not supported");
        string type = (string)Get(a, "type");
        width = type == "SCALAR" ? 1 : type == "VEC2" ? 2 : type == "VEC3" ? 3 : 4;
        int kind = Int(Get(a, "componentType"), 0), count = Int(Get(a, "count"), 0);
        int size = kind == 5126 || kind == 5125 ? 4 : kind == 5122 || kind == 5123 ? 2 : 1;
        int stride = Int(Get(view, "byteStride"), size * width);
        int start = Int(Get(view, "byteOffset"), 0) + Int(Get(a, "byteOffset"), 0);
        bool unit = Get(a, "normalized") is bool && (bool)Get(a, "normalized");
        var result = new double[count * width];
        for (int i = 0; i < count; ++i) {
            for (int k = 0; k < width; ++k) {
                int p = start + i * stride + k * size;
                double v;
                switch (kind) {
                    case 5126: v = BitConverter.ToSingle(m_bin, p); break;
                    case 5125: v = BitConverter.ToUInt32(m_bin, p); break;
                    case 5123: v = BitConverter.ToUInt16(m_bin, p) / (unit ? 65535.0 : 1); break;
                    case 5122: v = BitConverter.ToInt16(m_bin, p) / (unit ? 32767.0 : 1); break;
                    case 5121: v = m_bin[p] / (unit ? 255.0 : 1); break;
                    default: v = (sbyte)m_bin[p] / (unit ? 127.0 : 1); break;
                }
                result[i * width + k] = v;
            }
        }
        return result;
    }

    int[] Picture(int texture) {
        int image = Int(Get(At("textures", texture), "source"), 0);
        int[] p;
        if (m_pictures.TryGetValue(image, out p)) return p;
        object view = At("bufferViews", Int(Get(At("images", image), "bufferView"), 0));
        using (var stream = new MemoryStream(m_bin, Int(Get(view, "byteOffset"), 0), Int(Get(view, "byteLength"), 0)))
        using (var bitmap = new Bitmap(stream)) {
            var data = bitmap.LockBits(new Rectangle(0, 0, bitmap.Width, bitmap.Height), ImageLockMode.ReadOnly, PixelFormat.Format32bppArgb);
            p = new int[bitmap.Width * bitmap.Height + 2];
            p[0] = bitmap.Width;
            p[1] = bitmap.Height;
            Marshal.Copy(data.Scan0, p, 2, p.Length - 2);
            bitmap.UnlockBits(data);
        }
        return m_pictures[image] = p;
    }

    static double[] Product(double[] a, double[] b) {
        var m = new double[16];
        for (int c = 0; c < 4; ++c) for (int r = 0; r < 4; ++r) for (int k = 0; k < 4; ++k) m[c * 4 + r] += a[k * 4 + r] * b[c * 4 + k];
        return m;
    }
    static double[] Local(object n) {
        if (Get(n, "matrix") != null) return Nums(Get(n, "matrix"));
        double[] t = Nums(Get(n, "translation"), 0, 0, 0), q = Nums(Get(n, "rotation"), 0, 0, 0, 1), s = Nums(Get(n, "scale"), 1, 1, 1);
        double x = q[0], y = q[1], z = q[2], w = q[3];
        return new[] { (1 - 2 * (y * y + z * z)) * s[0], 2 * (x * y + z * w) * s[0], 2 * (x * z - y * w) * s[0], 0,
            2 * (x * y - z * w) * s[1], (1 - 2 * (x * x + z * z)) * s[1], 2 * (y * z + x * w) * s[1], 0,
            2 * (x * z + y * w) * s[2], 2 * (y * z - x * w) * s[2], (1 - 2 * (x * x + y * y)) * s[2], 0, t[0], t[1], t[2], 1 };
    }

    public ModelImporter(string path) {
        byte[] file = File.ReadAllBytes(path);
        int length = BitConverter.ToInt32(file, 12), next = 20 + length;
        m_gltf = Obj(new JavaScriptSerializer { MaxJsonLength = int.MaxValue, RecursionLimit = 1000 }.DeserializeObject(Encoding.UTF8.GetString(file, 20, length)));
        m_bin = new byte[BitConverter.ToInt32(file, next)];
        Array.Copy(file, next + 8, m_bin, 0, m_bin.Length);
        object extras = Get(m_gltf["asset"], "extras");
        Credit = Get(extras, "title") + " | " + Get(extras, "author") + " | " + Get(extras, "license") + " | " + Get(extras, "source");
        foreach (object root in (IList)Get(At("scenes", Int(Get(m_gltf, "scene"), 0)), "nodes"))
            Walk(Convert.ToInt32(root), new double[] { 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1 }, "");
        FindIslands();
    }

    readonly List<string> m_partNames = new List<string>();

    void Walk(int index, double[] parent, string trail) {
        object node = At("nodes", index);
        double[] m = Product(parent, Local(node));
        trail = trail.Split('/').Last() + "/" + Get(node, "name");
        if (Get(node, "mesh") != null) {
            foreach (object p in (IList)Get(At("meshes", Int(Get(node, "mesh"), 0)), "primitives"))
                if (Int(Get(p, "mode"), 4) == 4) Add(p, m, trail);
        }
        if (Get(node, "children") != null)
            foreach (object c in (IList)Get(node, "children")) Walk(Convert.ToInt32(c), m, trail);
    }

    void Add(object primitive, double[] m, string name) {
        object attributes = Get(primitive, "attributes");
        int width;
        double[] p = Read(Int(Get(attributes, "POSITION"), 0), out width);
        double[] order = Get(primitive, "indices") != null ? Read(Int(Get(primitive, "indices"), 0), out width) : Enumerable.Range(0, p.Length / 3).Select(i => (double)i).ToArray();

        object material = Get(primitive, "material") != null ? At("materials", Int(Get(primitive, "material"), 0)) : null;
        object look = Get(material, "pbrMetallicRoughness"), texture = Get(look, "baseColorTexture");
        double[] factor = Nums(Get(look, "baseColorFactor"), 1, 1, 1, 1), emits = Nums(Get(material, "emissiveFactor"), 0, 0, 0);
        double[] uv = texture != null ? Read(Int(Get(attributes, "TEXCOORD_" + Int(Get(texture, "texCoord"), 0)), 0), out width) : null;
        int[] picture = uv != null ? Picture(Int(Get(texture, "index"), 0)) : null;
        double rough = Num(Get(look, "roughnessFactor"), picture != null ? 0.6 : 1);

        int part = m_partNames.Count;
        m_partNames.Add(name + " m" + Int(Get(primitive, "material"), -1));
        // Points at the same place become one: files split them where the texture is cut
        var known = new Dictionary<string, int>();
        var map = new int[p.Length / 3];
        for (int i = 0; i < map.Length; ++i) {
            double x = p[i * 3], y = p[i * 3 + 1], z = p[i * 3 + 2];
            var w = new V3(m[0] * x + m[4] * y + m[8] * z + m[12], m[1] * x + m[5] * y + m[9] * z + m[13], m[2] * x + m[6] * y + m[10] * z + m[14]);
            string key = x.ToString("G6") + "," + y.ToString("G6") + "," + z.ToString("G6");
            if (!known.TryGetValue(key, out map[i])) {
                known[key] = map[i] = Points.Count;
                Points.Add(w);
            }
        }
        Func<double, double> srgb = v => Math.Pow(Math.Max(0, Math.Min(1, v)), 1 / 2.2);
        for (int i = 0; i + 2 < order.Length; i += 3) {
            int a = (int)order[i], b = (int)order[i + 1], c = (int)order[i + 2];
            if (map[a] == map[b] || map[b] == map[c] || map[a] == map[c]) continue;
            var color = new V3(1, 1, 1);
            if (picture != null) {
                color = new V3();
                const int kSteps = 5;
                int samples = 0, painted = 0;
                for (int u = 0; u < kSteps; ++u) {
                    for (int v = 0; u + v < kSteps; ++v, ++samples) {
                        double s = (u + 1 / 3.0) / kSteps, t = (v + 1 / 3.0) / kSteps, r = 1 - s - t;
                        double tu = uv[a * 2] * r + uv[b * 2] * s + uv[c * 2] * t, tv = uv[a * 2 + 1] * r + uv[b * 2 + 1] * s + uv[c * 2 + 1] * t;
                        int px = Math.Min(picture[0] - 1, (int)((tu - Math.Floor(tu)) * picture[0])), py = Math.Min(picture[1] - 1, (int)((tv - Math.Floor(tv)) * picture[1]));
                        int argb = picture[2 + py * picture[0] + px];
                        if (Holes && (argb >> 16 & 255) + (argb >> 8 & 255) + (argb & 255) < 24) continue; // black: nothing was painted there
                        ++painted;
                        color += new V3((argb >> 16 & 255) / 255.0, (argb >> 8 & 255) / 255.0, (argb & 255) / 255.0);
                    }
                }
                if (painted == 0) m_empty.Add(Tris.Count);
                color *= 1.0 / Math.Max(1, painted);
            }
            color = new V3(Math.Max(color.X * srgb(factor[0]), srgb(emits[0])), Math.Max(color.Y * srgb(factor[1]), srgb(emits[1])), Math.Max(color.Z * srgb(factor[2]), srgb(emits[2])));
            Tris.Add(new Tri { A = map[a], B = map[b], C = map[c], Part = part, Color = color, Shine = 0.12 + 0.6 * (1 - rough) });
        }
    }

    readonly List<int> m_empty = new List<int>();

    static bool IsRed(V3 c) { return c.X > 0.35 && c.X > 2 * c.Y; }

    // Of the head with headphones: what is black there really is, and nothing but them is. In metres, |x| from the middle.
    enum Zone { Body, Eyes, Black, Red }
    static Zone ZoneOf(V3 p) {
        double x = Math.Abs(p.X) * 1000, y = p.Y * 1000, z = p.Z * 1000;
        if (y > 70 && z > 4 && z < 35 && (x > 57 || y > 97 || (y > 88 && x > 53))) return Zone.Black; // over the head
        double cup = Math.Pow((z - 16) / 35, 2) + Math.Pow((y - 27) / 36, 2);
        double arm = Math.Sqrt(Math.Pow(z - 15, 2) + Math.Pow(y - 33, 2));
        if (x > 60 && y > 71) return Zone.Black;
        if (x > 62 && y > 56 && z > 3 && z < 30) return Zone.Red; // what holds the ears
        if (x > 66 && y > 35 && arm > 22 && arm < 33) return Zone.Red;
        if (cup < 1 && x > 39 + 0.25 * Math.Max(0, y)) return Zone.Black;
        if (x > 41 + 0.22 * Math.Max(0, y) && Math.Pow((z - 14) / 38, 2) + Math.Pow((y - 27) / 37, 2) < 1) return Zone.Black; // the pads
        if (x > 9 && x < 33 && y > 29 && y < 44 && z < -30) return Zone.Eyes;
        return Zone.Body;
    }

    public void FillHoles() {
        var around = new List<int>[Points.Count];
        for (int i = 0; i < around.Length; ++i) around[i] = new List<int>();
        for (int i = 0; i < Tris.Count; ++i) foreach (int k in new[] { Tris[i].A, Tris[i].B, Tris[i].C }) around[k].Add(i);
        var zones = Tris.Select(t => ZoneOf((Points[t.A] + Points[t.B] + Points[t.C]) * (1 / 3.0))).ToArray();
        var empty = new bool[Tris.Count];
        foreach (int i in m_empty) empty[i] = true;
        var red = new V3(0.59, 0.176, 0.18);
        var black = new V3(0.05, 0.05, 0.055);
        for (int i = 0; i < empty.Length; ++i) {
            V3 c = Tris[i].Color;
            V3 at = Points[Tris[i].A] * 1000;
            bool skin = !empty[i] && !IsRed(c) && c.Y > 0.4 && c.Y < c.X * 0.95;
            if (zones[i] == Zone.Body && skin && at.Y > 62 && at.Z > (at.X < 0 ? 12 : 4) && (Math.Abs(at.X) > 50 || at.Y > 92)) { Tris[i].Color = black; zones[i] = Zone.Black; }
            else if (zones[i] == Zone.Body && skin && at.X < 0 && at.Y > 52 && at.Z > -38 + 0.52 * (85 - at.Y)) empty[i] = true; // over the hair
            else if (zones[i] == Zone.Black && !empty[i] && (!IsRed(c) || Math.Abs(at.X) < 70 || at.Y > 40)) empty[i] = true; // skin and hair that ran over
            else if (zones[i] == Zone.Red && !empty[i]) { if (IsRed(c) || c.Y > 0.4) Tris[i].Color = red; else empty[i] = true; }
            else if (zones[i] == Zone.Body && !empty[i] && (IsRed(c) || (c.Y < 0.25 && c.Y < c.X && Points[Tris[i].A].Y < -0.038))) empty[i] = true; // hair on the clothes
        }
        for (int round = 0; round < 60; ++round) {
            var found = new Dictionary<int, V3>();
            for (int i = 0; i < empty.Length; ++i) {
                if (!empty[i] || round >= (zones[i] == Zone.Body ? 60 : zones[i] == Zone.Eyes ? 4 : zones[i] == Zone.Red ? 3 : 1)) continue;
                V3[] near = new[] { Tris[i].A, Tris[i].B, Tris[i].C }.SelectMany(k => around[k])
                    .Where(j => !empty[j] && (zones[j] == zones[i] || (zones[i] != Zone.Black && zones[i] != Zone.Red && zones[j] != Zone.Black && zones[j] != Zone.Red))).Select(j => Tris[j].Color).ToArray();
                if (near.Length > (zones[i] == Zone.Black ? 1 : 0)) found[i] = near.OrderBy(c => near.Sum(o => (o - c).Length)).First(); // one of them, not a mix
            }
            if (found.Count == 0) break;
            foreach (var f in found) { Tris[f.Key].Color = f.Value; empty[f.Key] = false; }
        }
        for (int i = 0; i < empty.Length; ++i) if (empty[i]) Tris[i].Color = black;
        for (int round = 0; round < 3; ++round) { // spots
            var colors = new V3[Tris.Count];
            Parallel.For(0, Tris.Count, i => {
                colors[i] = Tris[i].Color;
                if (zones[i] == Zone.Eyes) return;
                V3[] near = new[] { Tris[i].A, Tris[i].B, Tris[i].C }.SelectMany(k => around[k]).Distinct().Where(j => zones[j] == zones[i]).Select(j => Tris[j].Color).ToArray();
                if (near.Length > 4) colors[i] = near.OrderBy(c => near.Sum(o => (o - c).Length)).First();
            });
            for (int i = 0; i < colors.Length; ++i) Tris[i].Color = colors[i];
        }
    }

    void FindIslands() {
        var root = Enumerable.Range(0, Points.Count).ToArray();
        Func<int, int> find = i => { while (root[i] != i) i = root[i] = root[root[i]]; return i; };
        foreach (Tri t in Tris) { root[find(t.A)] = find(t.B); root[find(t.B)] = find(t.C); }
        var ids = new Dictionary<int, Island>();
        foreach (Tri t in Tris) {
            int r = find(t.A);
            Island island;
            if (!ids.TryGetValue(r, out island)) {
                ids[r] = island = new Island { Id = Islands.Count, Part = t.Part, Name = m_partNames[t.Part] };
                Islands.Add(island);
            }
            t.Island = island.Id;
            ++island.Count;
            foreach (int k in new[] { t.A, t.B, t.C }) {
                V3 p = Points[k];
                island.Low = new V3(Math.Min(island.Low.X, p.X), Math.Min(island.Low.Y, p.Y), Math.Min(island.Low.Z, p.Z));
                island.High = new V3(Math.Max(island.High.X, p.X), Math.Max(island.High.Y, p.Y), Math.Max(island.High.Z, p.Z));
            }
        }
    }

    // Changes

    // Once Removed, Prop and Blade were chosen for each island
    public void ApplyIslands() {
        Tris.RemoveAll(t => Islands[t.Island].Removed);
        foreach (Tri t in Tris) {
            t.Prop = Islands[t.Island].Prop;
            t.Blade = Islands[t.Island].Blade;
        }
    }

    public void Brighten(double gamma) {
        foreach (Tri t in Tris) t.Color = new V3(Math.Pow(t.Color.X, gamma), Math.Pow(t.Color.Y, gamma), Math.Pow(t.Color.Z, gamma));
    }

    // `turn` in degrees around Y, so that the front looks along -Z, then moved and scaled to metres
    public void Place(V3 centre, double turn, double scale) {
        double c = Math.Cos(turn * Math.PI / 180), s = Math.Sin(turn * Math.PI / 180);
        Func<V3, V3> place = p => { p = p - centre; return new V3((p.X * c + p.Z * s) * scale, p.Y * scale, (p.Z * c - p.X * s) * scale); };
        for (int i = 0; i < Points.Count; ++i) Points[i] = place(Points[i]);
        for (int i = 0; i < PropCentres.Count; ++i) PropCentres[i] = place(PropCentres[i]);
    }

    // For scans, far too dense for Simplify(): the points of each cube of that size become one
    public void Gather(double size) {
        var cells = new Dictionary<string, int>();
        var map = new int[Points.Count];
        var sums = new List<V3>();
        var counts = new List<int>();
        for (int i = 0; i < map.Length; ++i) {
            V3 p = Points[i];
            string key = Math.Floor(p.X / size) + "," + Math.Floor(p.Y / size) + "," + Math.Floor(p.Z / size);
            if (!cells.TryGetValue(key, out map[i])) { cells[key] = map[i] = sums.Count; sums.Add(new V3()); counts.Add(0); }
            sums[map[i]] += p;
            ++counts[map[i]];
        }
        var colors = new V3[sums.Count];
        var weights = new double[sums.Count];
        foreach (Tri t in Tris) {
            double area = Normal(t).Length + 1e-12;
            foreach (int k in new[] { map[t.A], map[t.B], map[t.C] }) { colors[k] += t.Color * area; weights[k] += area; }
        }
        Points = sums.Select((s, i) => s * (1.0 / counts[i])).ToList();
        var known = new HashSet<string>();
        var kept = new List<Tri>();
        foreach (Tri t in Tris) {
            t.A = map[t.A]; t.B = map[t.B]; t.C = map[t.C];
            if (t.A == t.B || t.B == t.C || t.A == t.C || !known.Add(string.Join(",", new[] { t.A, t.B, t.C }.OrderBy(k => k)))) continue;
            t.Color = (colors[t.A] * (1 / weights[t.A]) + colors[t.B] * (1 / weights[t.B]) + colors[t.C] * (1 / weights[t.C])) * (1 / 3.0);
            kept.Add(t);
        }
        Tris = kept;
    }

    // What an orthographic camera sees: the triangle at each pixel. Blades hide nothing.
    int[] Look(V3 way, int size, double reach, bool withBlades) {
        V3 u = V3.Cross(way, Math.Abs(way.Y) < 0.9 ? new V3(0, 1, 0) : new V3(0, 0, -1)).Unit, v = V3.Cross(u, way);
        var ids = new int[size * size];
        var depth = new double[size * size];
        for (int i = 0; i < ids.Length; ++i) { ids[i] = -1; depth[i] = 1e30; }
        var x = new double[Points.Count];
        var y = new double[Points.Count];
        var z = new double[Points.Count];
        for (int i = 0; i < Points.Count; ++i) {
            x[i] = (V3.Dot(Points[i], u) / reach + 1) * size / 2;
            y[i] = (1 - V3.Dot(Points[i], v) / reach) * size / 2;
            z[i] = V3.Dot(Points[i], way);
        }
        for (int i = 0; i < Tris.Count; ++i) {
            Tri t = Tris[i];
            if (t.Blade && !withBlades) continue;
            double ax = x[t.A], ay = y[t.A], bx = x[t.B], by = y[t.B], cx = x[t.C], cy = y[t.C], area = (bx - ax) * (cy - ay) - (by - ay) * (cx - ax);
            if (Math.Abs(area) < 1e-9) continue;
            int x0 = Math.Max(0, (int)Math.Ceiling(Math.Min(ax, Math.Min(bx, cx)) - 0.5)), x1 = Math.Min(size - 1, (int)(Math.Max(ax, Math.Max(bx, cx)) - 0.5));
            int y0 = Math.Max(0, (int)Math.Ceiling(Math.Min(ay, Math.Min(by, cy)) - 0.5)), y1 = Math.Min(size - 1, (int)(Math.Max(ay, Math.Max(by, cy)) - 0.5));
            for (int py = y0; py <= y1; ++py) {
                for (int px = x0; px <= x1; ++px) {
                    double qx = px + 0.5, qy = py + 0.5;
                    double r = ((bx - qx) * (cy - qy) - (by - qy) * (cx - qx)) / area, s = ((cx - qx) * (ay - qy) - (cy - qy) * (ax - qx)) / area;
                    if (r < 0 || s < 0 || r + s > 1) continue;
                    double d = r * z[t.A] + s * z[t.B] + (1 - r - s) * z[t.C];
                    if (d >= depth[py * size + px]) continue;
                    depth[py * size + px] = d;
                    ids[py * size + px] = i;
                }
            }
        }
        return ids;
    }

    double Reach() { return Points.Max(p => p.Length) * 1.01; }

    public int RemoveHidden(int views, int size) {
        double reach = Reach();
        var seen = new bool[Tris.Count];
        Parallel.For(0, views, i => {
            double y = 1 - 2 * (i + 0.5) / views, r = Math.Sqrt(1 - y * y), a = i * 2.399963;
            foreach (int id in Look(new V3(Math.Cos(a) * r, y, Math.Sin(a) * r), size, reach, false)) if (id >= 0) seen[id] = true;
        });
        int before = Tris.Count;
        Tris = Tris.Where((t, i) => seen[i] || t.Blade).ToList();
        return before - Tris.Count;
    }

    // Simplification by edge collapse (Garland and Heckbert): always the edge that changes the shape least.
    struct Quadric {
        double a, b, c, d, e, f, g, h, i, j;
        public void Plane(V3 n, V3 at, double weight) {
            double w = -V3.Dot(n, at);
            a += weight * n.X * n.X; b += weight * n.X * n.Y; c += weight * n.X * n.Z; d += weight * n.X * w;
            e += weight * n.Y * n.Y; f += weight * n.Y * n.Z; g += weight * n.Y * w;
            h += weight * n.Z * n.Z; i += weight * n.Z * w; j += weight * w * w;
        }
        public static Quadric operator +(Quadric p, Quadric q) {
            return new Quadric { a = p.a + q.a, b = p.b + q.b, c = p.c + q.c, d = p.d + q.d, e = p.e + q.e, f = p.f + q.f, g = p.g + q.g, h = p.h + q.h, i = p.i + q.i, j = p.j + q.j };
        }
        public double Error(V3 p) {
            return p.X * (a * p.X + 2 * (b * p.Y + c * p.Z + d)) + p.Y * (e * p.Y + 2 * (f * p.Z + g)) + p.Z * (h * p.Z + 2 * i) + j;
        }
        public bool Best(out V3 p) {
            double det = a * (e * h - f * f) - b * (b * h - c * f) + c * (b * f - c * e), size = a + e + h;
            p = new V3();
            if (Math.Abs(det) < 1e-4 * size * size * size) return false;
            p = new V3((-d * (e * h - f * f) + g * (b * h - c * f) - i * (b * f - c * e)) / det,
                (d * (b * h - c * f) - g * (a * h - c * c) + i * (a * f - b * c)) / det,
                (-d * (b * f - c * e) + g * (a * f - b * c) - i * (a * e - b * b)) / det);
            return true;
        }
    }
    struct Edge { public double Cost; public int A, B, StampA, StampB; public V3 To; }

    V3 Normal(Tri t) { return V3.Cross(Points[t.B] - Points[t.A], Points[t.C] - Points[t.A]); }

    public void Simplify(int target) {
        List<Tri> before = Tris.Select(t => new Tri { A = t.A, B = t.B, C = t.C, Part = t.Part, Color = t.Color, Shine = t.Shine }).ToList();
        V3[] old = Points.ToArray();
        int n = Points.Count;
        var q = new Quadric[n];
        var around = new List<int>[n];
        var stamp = new int[n];
        for (int i = 0; i < n; ++i) around[i] = new List<int>();
        var sides = new Dictionary<long, int>();
        Func<int, int, long> key = (a, b) => (long)Math.Min(a, b) << 32 | (uint)Math.Max(a, b);
        for (int i = 0; i < Tris.Count; ++i) {
            Tri t = Tris[i];
            V3 normal = Normal(t);
            foreach (int k in new[] { t.A, t.B, t.C }) { q[k].Plane(normal.Unit, Points[k], normal.Length); around[k].Add(i); }
            foreach (long e in new[] { key(t.A, t.B), key(t.B, t.C), key(t.C, t.A) }) { int c; sides.TryGetValue(e, out c); sides[e] = c + 1; }
        }
        foreach (Tri t in Tris) { // open edges keep their place
            V3 normal = Normal(t).Unit;
            foreach (var e in new[] { new[] { t.A, t.B }, new[] { t.B, t.C }, new[] { t.C, t.A } }) {
                if (sides[key(e[0], e[1])] != 1) continue;
                V3 along = Points[e[1]] - Points[e[0]], wall = V3.Cross(along, normal).Unit;
                foreach (int k in e) q[k].Plane(wall, Points[k], V3.Dot(along, along) * 2);
            }
        }
        var heap = new List<Edge>();
        Action<Edge> push = e => {
            heap.Add(e);
            int i = heap.Count - 1;
            while (i > 0 && heap[(i - 1) / 2].Cost > e.Cost) { heap[i] = heap[(i - 1) / 2]; i = (i - 1) / 2; }
            heap[i] = e;
        };
        Func<Edge> pop = () => {
            Edge top = heap[0], last = heap[heap.Count - 1];
            heap.RemoveAt(heap.Count - 1);
            for (int i = 0; heap.Count > 0;) {
                int c = i * 2 + 1;
                if (c + 1 < heap.Count && heap[c + 1].Cost < heap[c].Cost) ++c;
                if (c >= heap.Count || heap[c].Cost >= last.Cost) { heap[i] = last; break; }
                heap[i] = heap[c];
                i = c;
            }
            return top;
        };
        Action<int, int> offer = (a, b) => {
            Quadric sum = q[a] + q[b];
            V3 best = (Points[a] + Points[b]) * 0.5, exact;
            double cost = sum.Error(best), length = (Points[a] - Points[b]).Length;
            foreach (V3 p in new[] { Points[a], Points[b] }) if (sum.Error(p) < cost) { best = p; cost = sum.Error(p); }
            if (sum.Best(out exact) && (exact - (Points[a] + Points[b]) * 0.5).Length < length * 1.5 && sum.Error(exact) < cost) { best = exact; cost = sum.Error(exact); }
            push(new Edge { Cost = Math.Max(cost, 0) + 1e-9 * length * length * length * length, A = a, B = b, StampA = stamp[a], StampB = stamp[b], To = best });
        };
        foreach (long e in sides.Keys) offer((int)(e >> 32), (int)(e & 0xFFFFFFFF));

        var dead = new bool[Tris.Count];
        int left = Tris.Count;
        while (left > target && heap.Count > 0) {
            Edge e = pop();
            if (stamp[e.A] != e.StampA || stamp[e.B] != e.StampB) continue;
            bool folds = false;
            foreach (int end in new[] { e.A, e.B }) {
                foreach (int i in around[end]) {
                    Tri t = Tris[i];
                    bool a = t.A == e.A || t.B == e.A || t.C == e.A, b = t.A == e.B || t.B == e.B || t.C == e.B;
                    if (dead[i] || (a && b)) continue;
                    V3 p0 = t.A == end ? e.To : Points[t.A], p1 = t.B == end ? e.To : Points[t.B], p2 = t.C == end ? e.To : Points[t.C];
                    if (V3.Dot(V3.Cross(p1 - p0, p2 - p0).Unit, Normal(t).Unit) < 0.2) { folds = true; break; }
                }
                if (folds) break;
            }
            if (folds) continue;
            Points[e.A] = e.To;
            q[e.A] = q[e.A] + q[e.B];
            ++stamp[e.A];
            stamp[e.B] = -1;
            foreach (int i in around[e.B]) {
                Tri t = Tris[i];
                if (dead[i]) continue;
                if (t.A == e.A || t.B == e.A || t.C == e.A) { dead[i] = true; --left; continue; }
                if (t.A == e.B) t.A = e.A;
                if (t.B == e.B) t.B = e.A;
                if (t.C == e.B) t.C = e.A;
                around[e.A].Add(i);
            }
            around[e.A].RemoveAll(i => dead[i]);
            foreach (int k in around[e.A].SelectMany(i => new[] { Tris[i].A, Tris[i].B, Tris[i].C }).Distinct().Where(k => k != e.A).ToList()) offer(e.A, k);
        }
        Tris = Tris.Where((t, i) => !dead[i] && Normal(t).Length > 0).ToList();
        Recolor(before, old);
    }

    // Each triangle takes the average colour of what it replaces.
    void Recolor(List<Tri> before, V3[] old) {
        var sums = new V3[Tris.Count];
        var weights = new double[Tris.Count];
        var parts = Tris.Select((t, i) => i).GroupBy(i => Tris[i].Part).ToDictionary(g => g.Key, g => g.ToArray());
        V3[] normals = Tris.Select(t => Normal(t).Unit).ToArray();
        Parallel.ForEach(before, t => {
            int[] near;
            if (!parts.TryGetValue(t.Part, out near)) return;
            V3 p = (old[t.A] + old[t.B] + old[t.C]) * (1 / 3.0), normal = V3.Cross(old[t.B] - old[t.A], old[t.C] - old[t.A]);
            double best = 1e30, area = normal.Length;
            int found = -1;
            foreach (int i in near) {
                double d = Distance(p, Points[Tris[i].A], Points[Tris[i].B], Points[Tris[i].C], best) * (V3.Dot(normal.Unit, normals[i]) > 0.3 ? 1 : 9);
                if (d < best) { best = d; found = i; }
            }
            if (found >= 0) lock (sums) { sums[found] += t.Color * area; weights[found] += area; }
        });
        for (int i = 0; i < sums.Length; ++i) if (weights[i] > 0) Tris[i].Color = sums[i] * (1 / weights[i]);
    }

    static double Distance(V3 p, V3 a, V3 b, V3 c, double limit) { // squared, to a triangle
        V3 ab = b - a, ac = c - a, ap = p - a;
        V3 m = (a + b + c) * (1 / 3.0);
        double far = Math.Sqrt(Math.Max((a - m).Length, Math.Max((b - m).Length, (c - m).Length))), d = (p - m).Length - far * far;
        if (d > 0 && d * d > limit) return 1e30;
        double d1 = V3.Dot(ab, ap), d2 = V3.Dot(ac, ap);
        if (d1 <= 0 && d2 <= 0) return V3.Dot(ap, ap);
        V3 n = V3.Cross(ab, ac);
        double nn = V3.Dot(n, n), v = V3.Dot(V3.Cross(ap, ac), n) / nn, w = V3.Dot(V3.Cross(ab, ap), n) / nn;
        if (v >= 0 && w >= 0 && v + w <= 1) { double h = V3.Dot(ap, n); return h * h / nn; }
        return Math.Min(Segment(p, a, b), Math.Min(Segment(p, b, c), Segment(p, c, a)));
    }
    static double Segment(V3 p, V3 a, V3 b) {
        V3 ab = b - a;
        V3 away = p - (a + ab * Math.Max(0, Math.Min(1, V3.Dot(p - a, ab) / Math.Max(1e-30, V3.Dot(ab, ab)))));
        return V3.Dot(away, away);
    }

    // The result

    // `ways`: which way each propeller turns. See loadMesh() in src/drone_model.cpp.
    public string Save(string path, int[] ways) {
        var around = new Dictionary<int, List<int>>();
        for (int i = 0; i < Tris.Count; ++i) {
            foreach (int k in new[] { Tris[i].A, Tris[i].B, Tris[i].C }) {
                List<int> list;
                if (!around.TryGetValue(k, out list)) around[k] = list = new List<int>();
                list.Add(i);
            }
        }
        V3[] normals = Tris.Select(t => Normal(t)).ToArray();
        var corners = new Dictionary<string, int>();
        var vertices = new MemoryStream();
        var faces = new MemoryStream();
        var vw = new BinaryWriter(vertices);
        var fw = new BinaryWriter(faces);
        Func<double, short> tens = m => checked((short)Math.Round(m * 100000)); // hundredths of a millimetre
        Func<double, byte> part = v => (byte)Math.Round(Math.Max(0, Math.Min(1, v)) * 255);
        for (int i = 0; i < Tris.Count; ++i) {
            Tri t = Tris[i];
            foreach (int k in new[] { t.A, t.B, t.C }) {
                var smooth = new V3(); // sharp edges stay sharp
                foreach (int j in around[k]) if (V3.Dot(normals[j].Unit, normals[i].Unit) > 0.75) smooth += normals[j];
                smooth = smooth.Unit;
                V3 p = Points[k];
                var v = new MemoryStream();
                var w = new BinaryWriter(v);
                w.Write(tens(p.X)); w.Write(tens(p.Y)); w.Write(tens(p.Z));
                w.Write((sbyte)Math.Round(smooth.X * 127)); w.Write((sbyte)Math.Round(smooth.Y * 127)); w.Write((sbyte)Math.Round(smooth.Z * 127));
                w.Write((sbyte)t.Prop);
                string key = Convert.ToBase64String(v.ToArray());
                int id;
                if (!corners.TryGetValue(key, out id)) { corners[key] = id = corners.Count; vw.Write(v.ToArray()); }
                fw.Write(checked((ushort)id));
            }
            fw.Write(part(t.Color.X)); fw.Write(part(t.Color.Y)); fw.Write(part(t.Color.Z)); fw.Write(part(t.Shine)); fw.Write((byte)(t.Blade ? 1 : 0)); fw.Write((byte)0);
        }
        using (var w = new BinaryWriter(File.Create(path))) {
            w.Write(Encoding.ASCII.GetBytes("FPV1"));
            w.Write((ushort)corners.Count); w.Write((ushort)Tris.Count); w.Write((ushort)PropCentres.Count); w.Write((ushort)0);
            for (int i = 0; i < PropCentres.Count; ++i) {
                w.Write(tens(PropCentres[i].X)); w.Write(tens(PropCentres[i].Y)); w.Write(tens(PropCentres[i].Z)); w.Write((short)ways[i]);
            }
            w.Write(vertices.ToArray());
            w.Write(faces.ToArray());
        }
        return Tris.Count + " triangles, " + corners.Count + " vertices";
    }

    // To look at a file: from above, from the front (from +Z) and from the side. `color` picks each triangle's own colour or one per island.
    public Bitmap Sheet(int size, bool byIsland) {
        return Sheet(size, byIsland, Reach(), new V3(0, -1, 0), new V3(0, -0.35, -1).Unit, new V3(-1, 0, 0));
    }
    // `reach`: metres from the middle of each picture to its sides
    public Bitmap Sheet(int size, bool byIsland, double reach, params V3[] ways) {
        var sheet = new Bitmap(size * ways.Length, size);
        for (int k = 0; k < ways.Length; ++k) {
            int[] ids = Look(ways[k], size, reach, true);
            for (int i = 0; i < ids.Length; ++i) {
                Color c = Color.FromArgb(150, 170, 190);
                if (ids[i] >= 0) {
                    Tri t = Tris[ids[i]];
                    double light = 0.45 + 0.55 * Math.Abs(V3.Dot(Normal(t).Unit, (ways[k] + new V3(0.3, -0.4, 0.2)).Unit));
                    int h = byIsland ? t.Island * 7919 + 13 : 0;
                    V3 own = byIsland ? new V3((h * 37 % 200 + 55) / 255.0, (h * 91 % 200 + 55) / 255.0, (h * 53 % 200 + 55) / 255.0) : t.Color * 0.92 + new V3(0.08, 0.08, 0.08);
                    c = Color.FromArgb((int)(own.X * light * 255), (int)(own.Y * light * 255), (int)(own.Z * light * 255));
                }
                sheet.SetPixel(k * size + i % size, i / size, c);
            }
        }
        return sheet;
    }
}
