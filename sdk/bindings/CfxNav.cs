// C# 5+, no engine dependencies. Use one instance per independent grid.
// World transforms, physics and persistent actor identities stay in the engine.
using System;
using System.Runtime.InteropServices;
using Microsoft.Win32.SafeHandles;

namespace Cfx
{
    [Flags] public enum NavFlags : uint { Default = 0, FourWay = 1, Terrain = 2, QueryOnly = 4 }
    public sealed class NavException : InvalidOperationException {
        public readonly int Code;
        internal NavException(int code,string message) : base(message) { Code = code; }
    }
    [StructLayout(LayoutKind.Sequential)]
    public struct NavPoint { public float X, Y; }
    [StructLayout(LayoutKind.Sequential)]
    public struct NavEdit {
        public uint Cell, Value;
        public NavEdit(uint cell, uint value) { Cell = cell; Value = value; }
    }
    [StructLayout(LayoutKind.Sequential)]
    public struct NavMove {
        public uint Slot, Cell;
        public NavMove(uint slot, uint cell) { Slot = slot; Cell = cell; }
    }
    [StructLayout(LayoutKind.Sequential)]
    public struct NavMetrics {
        public uint Version, Regions;
        public ulong Ticks;
        public double Spawned, Remaining, Arrived;
    }

    // Native calls pin blittable arrays during each call. Reuse the arrays in Update.
    public sealed class NavGrid : IDisposable
    {
#if (UNITY_IOS || UNITY_WEBGL) && !UNITY_EDITOR
        const string Library = "__Internal";
#else
        const string Library = "cfx_nav";
#endif
        const CallingConvention Cdecl = CallingConvention.Cdecl;
        public const uint None = UInt32.MaxValue;
        public const int Limit = -8, Stale = -9;
        public readonly uint Width, Height;
        readonly Handle handle;

        sealed class Handle : SafeHandleZeroOrMinusOneIsInvalid {
            public Handle(IntPtr ptr) : base(true) { SetHandle(ptr); }
            protected override bool ReleaseHandle() { cfx_nav_destroy(handle); return true; }
        }
        // Reuse one workspace per concurrent caller. A query can outlive a grid.
        public sealed class Query : SafeHandleZeroOrMinusOneIsInvalid {
            public Query(uint maxNodes) : base(true) {
                SetHandle(cfx_nav_query_create(maxNodes));
                if (IsInvalid) throw new ArgumentException("Invalid query size or insufficient memory");
            }
            protected override bool ReleaseHandle() { cfx_nav_query_destroy(handle); return true; }
        }

        [DllImport(Library, CallingConvention=Cdecl)] static extern uint cfx_nav_version();
        [DllImport(Library, CallingConvention=Cdecl)] static extern IntPtr cfx_nav_error(int code);
        [DllImport(Library, CallingConvention=Cdecl)] static extern IntPtr cfx_nav_create(uint w,uint h,NavFlags flags,uint side);
        [DllImport(Library, CallingConvention=Cdecl)] static extern void cfx_nav_destroy(IntPtr h);
        [DllImport(Library, CallingConvention=Cdecl)] static extern int cfx_nav_build(Handle h,[In] byte[] tiles,uint stride,[In] uint[] goals,uint n);
        [DllImport(Library, CallingConvention=Cdecl)] static extern int cfx_nav_patch(Handle h,[In] NavEdit[] edits,uint count);
        [DllImport(Library, CallingConvention=Cdecl)] static extern int cfx_nav_retarget(Handle h,[In] uint[] goals,uint n);
        [DllImport(Library, CallingConvention=Cdecl)] static extern int cfx_nav_reserve_updates(Handle h,uint edits,uint goals);
        [DllImport(Library, CallingConvention=Cdecl)] static extern int cfx_nav_begin_build(Handle h,[In] uint[] goals,uint n);
        [DllImport(Library, CallingConvention=Cdecl)] static extern int cfx_nav_write_tiles(Handle h,uint first,[In] byte[] tiles,uint count);
        [DllImport(Library, CallingConvention=Cdecl)] static extern int cfx_nav_begin_update(Handle h,[In] NavEdit[] edits,uint n,[In] uint[] goals,uint k);
        [DllImport(Library, CallingConvention=Cdecl)] static extern int cfx_nav_pump(Handle h,uint units);
        [DllImport(Library, CallingConvention=Cdecl)] static extern void cfx_nav_cancel_update(Handle h);
        [DllImport(Library, CallingConvention=Cdecl)] static extern uint cfx_nav_next(Handle h,uint cell);
        [DllImport(Library, CallingConvention=Cdecl)] static extern int cfx_nav_next_batch(Handle h,[In] uint[] cells,uint n,[Out] uint[] output);
        [DllImport(Library, CallingConvention=Cdecl)] static extern int cfx_nav_directions(Handle h,[In] uint[] cells,uint n,[Out] NavPoint[] output);
        [DllImport(Library, CallingConvention=Cdecl)] static extern int cfx_nav_direction_codes(Handle h,[In] uint[] cells,uint n,[Out] byte[] output);
        [DllImport(Library, CallingConvention=Cdecl)] static extern int cfx_nav_update_codes(Handle h,[In] NavMove[] moves,uint n,[In,Out] byte[] output,uint slots);
        [DllImport(Library, CallingConvention=Cdecl)] static extern int cfx_nav_path(Handle h,uint start,[Out] uint[] path,uint cap);
        [DllImport(Library, CallingConvention=Cdecl)] static extern IntPtr cfx_nav_query_create(uint maxNodes);
        [DllImport(Library, CallingConvention=Cdecl)] static extern void cfx_nav_query_destroy(IntPtr q);
        [DllImport(Library, CallingConvention=Cdecl)] static extern int cfx_nav_find_path(Handle h,Query q,uint start,uint goal,[Out] uint[] path,uint cap,out uint cost);
        [DllImport(Library, CallingConvention=Cdecl)] static extern int cfx_nav_query_begin(Handle h,Query q,uint start,uint goal);
        [DllImport(Library, CallingConvention=Cdecl)] static extern int cfx_nav_query_pump(Handle h,Query q,uint units);
        [DllImport(Library, CallingConvention=Cdecl)] static extern int cfx_nav_query_result(Handle h,Query q,[Out] uint[] path,uint cap,out uint cost);
        [DllImport(Library, CallingConvention=Cdecl)] static extern int cfx_nav_spawn(Handle h,uint cell,double mass);
        [DllImport(Library, CallingConvention=Cdecl)] static extern int cfx_nav_spawn_uniform(Handle h,double mass,uint minCost);
        [DllImport(Library, CallingConvention=Cdecl)] static extern int cfx_nav_clear(Handle h);
        [DllImport(Library, CallingConvention=Cdecl)] static extern int cfx_nav_congestion(Handle h,double drag,double minimum);
        [DllImport(Library, CallingConvention=Cdecl)] static extern int cfx_nav_step(Handle h,double speed,uint ticks);
        [DllImport(Library, CallingConvention=Cdecl)] static extern int cfx_nav_sample(Handle h,[Out] NavPoint[] points,uint capacity);
        [DllImport(Library, CallingConvention=Cdecl)] static extern int cfx_nav_density(Handle h,[In] uint[] ids,uint count,[Out] float[] rho);
        [DllImport(Library, CallingConvention=Cdecl)] static extern int cfx_nav_stats(Handle h,out NavMetrics metrics);

        static int Check(int result) {
            if (result < 0) throw new NavException(result,Marshal.PtrToStringAnsi(cfx_nav_error(result)));
            return result;
        }
        static uint Count(Array input,Array output,int count) {
            if (input == null || output == null) throw new ArgumentNullException();
            if (count == -1) count = input.Length;
            if (count < 0 || count > input.Length || count > output.Length) throw new ArgumentOutOfRangeException("count");
            return (uint)count;
        }

        public NavGrid(uint width,uint height,NavFlags flags = NavFlags.Default,uint volumeSide = 0) {
            if ((cfx_nav_version() >> 16) != 1) throw new NotSupportedException("CFX Nav ABI version mismatch");
            IntPtr p = cfx_nav_create(width,height,flags,volumeSide);
            if (p == IntPtr.Zero) throw new ArgumentException("Cannot create grid. Check dimensions, flags and volumeSide.");
            handle = new Handle(p);
            Width = width; Height = height;
        }
        public void Dispose() { handle.Dispose(); }
        public void Build(byte[] tiles,uint[] goals,uint stride = 0) {
            if (stride == 0) stride = Width;
            if (tiles == null || goals == null) throw new ArgumentNullException();
            if (stride < Width || (ulong)stride*(Height-1)+Width > (ulong)tiles.LongLength)
                throw new ArgumentException("Inconsistent tile length or stride");
            Check(cfx_nav_build(handle,tiles,stride,goals,(uint)goals.Length));
        }
        public void Patch(NavEdit[] edits,int count = -1) {
            Check(cfx_nav_patch(handle,edits,Count(edits,edits,count)));
        }
        public void Retarget(uint[] goals) {
            if (goals == null) throw new ArgumentNullException("goals");
            Check(cfx_nav_retarget(handle,goals,(uint)goals.Length));
        }
        public uint Next(uint cell) { return cfx_nav_next(handle,cell); }
        public void ReserveUpdates(uint edits,uint goals) { Check(cfx_nav_reserve_updates(handle,edits,goals)); }
        // Supply chunks in cell order. The byte buffer can be reused as soon
        // as WriteTiles returns. After the final chunk call Pump until true.
        public void BeginBuild(uint[] goals) {
            if (goals == null) throw new ArgumentNullException("goals");
            Check(cfx_nav_begin_build(handle,goals,(uint)goals.Length));
        }
        public void WriteTiles(uint first,byte[] tiles,int count = -1) {
            Check(cfx_nav_write_tiles(handle,first,tiles,Count(tiles,tiles,count)));
        }
        public void BeginUpdate(NavEdit[] edits,uint[] replacementGoals = null) {
            Check(cfx_nav_begin_update(handle,edits,edits == null ? 0u : (uint)edits.Length,
                                       replacementGoals,replacementGoals == null ? 0u : (uint)replacementGoals.Length));
        }
        // True only when the complete replacement field is now visible.
        public bool Pump(uint workUnits) { return Check(cfx_nav_pump(handle,workUnits)) == 0; }
        public void CancelUpdate() { cfx_nav_cancel_update(handle); }
        public void NextBatch(uint[] cells,uint[] output,int count = -1) {
            Check(cfx_nav_next_batch(handle,cells,Count(cells,output,count),output));
        }
        public void Directions(uint[] cells,NavPoint[] output,int count = -1) {
            Check(cfx_nav_directions(handle,cells,Count(cells,output,count),output));
        }
        // Initialize once, then refresh whenever Stats.Version changes.
        public void DirectionCodes(uint[] cells,byte[] output,int count = -1) {
            Check(cfx_nav_direction_codes(handle,cells,Count(cells,output,count),output));
        }
        public void UpdateCodes(NavMove[] moves,byte[] output,int count = -1) {
            if (output == null) throw new ArgumentNullException("output");
            Check(cfx_nav_update_codes(handle,moves,Count(moves,moves,count),output,(uint)output.Length));
        }
        // Full length including the goal. Pass null to query size.
        public int Path(uint start,uint[] output) {
            return Check(cfx_nav_path(handle,start,output,output == null ? 0u : (uint)output.Length));
        }
        public int FindPath(Query query,uint start,uint goal,uint[] output,out uint cost) {
            if (query == null) throw new ArgumentNullException("query");
            return Check(cfx_nav_find_path(handle,query,start,goal,output,output == null ? 0u : (uint)output.Length,out cost));
        }
        public void BeginQuery(Query query,uint start,uint goal) {
            if (query == null) throw new ArgumentNullException("query");
            Check(cfx_nav_query_begin(handle,query,start,goal));
        }
        // True when QueryResult is available. A map change throws NavException(Stale).
        public bool PumpQuery(Query query,uint units) {
            if (query == null) throw new ArgumentNullException("query");
            return Check(cfx_nav_query_pump(handle,query,units)) == 0;
        }
        public int QueryResult(Query query,uint[] output,out uint cost) {
            if (query == null) throw new ArgumentNullException("query");
            return Check(cfx_nav_query_result(handle,query,output,output == null ? 0u : (uint)output.Length,out cost));
        }
        public void Spawn(uint cell,double mass) { Check(cfx_nav_spawn(handle,cell,mass)); }
        public void SpawnUniform(double mass,uint minCost = 0) { Check(cfx_nav_spawn_uniform(handle,mass,minCost)); }
        public void Clear() { Check(cfx_nav_clear(handle)); }
        public void Congestion(double drag,double minimum) { Check(cfx_nav_congestion(handle,drag,minimum)); }
        public void Step(double speed,uint ticks = 1) { Check(cfx_nav_step(handle,speed,ticks)); }
        public int Sample(NavPoint[] output) {
            if (output == null) throw new ArgumentNullException("output");
            return Check(cfx_nav_sample(handle,output,(uint)output.Length));
        }
        public void Density(uint[] ids,float[] output,int count = -1) {
            Check(cfx_nav_density(handle,ids,Count(ids,output,count),output));
        }
        public NavMetrics Stats {
            get { NavMetrics m; Check(cfx_nav_stats(handle,out m)); return m; }
        }
    }
}
