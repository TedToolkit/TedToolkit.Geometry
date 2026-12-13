// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the clean-only commit and shared content keys of solidcore/src/geom/check_memo.rs.

namespace TedToolkit.Geometry;

/// <summary>Shares successful planar support checks across full-body validation calls.</summary>
/// <remarks>A successful topology preflight may be reused for the same body when all its structural inputs match.
/// Geometry, trim and gap checks still run.
/// Only a completed check with no findings contributes new entries. The default <see cref="Brep.CheckBrep"/>
/// runs independently of this memo.</remarks>
public sealed class BrepValidationMemo
{
    private const int Capacity = 1 << 20;
    private readonly object _gate = new();
    private readonly HashSet<UInt128> _clean = [];

    private sealed record TopologyReading(WeakReference<Brep> Body, long[] Fields);
    private TopologyReading? _topology;

    /// <summary>Gets the number of distinct planar support checks retained.</summary>
    public int Count { get { lock (_gate) return _clean.Count; } }

    /// <summary>Runs the whole-body check and reports the number of previously clean planar supports reused.</summary>
    public BrepValidationReport Check(Brep body, out int reusedPlanarSupports, BrepValidationLevel level = BrepValidationLevel.Basic,
        BrepToleranceScope scope = BrepToleranceScope.Body, CancellationToken cancellationToken = default) =>
        Check(body, out reusedPlanarSupports, out _, level, scope, cancellationToken);

    /// <summary>Checks the body and also reports whether its unchanged topology preflight was reused.</summary>
    public BrepValidationReport Check(Brep body, out int reusedPlanarSupports, out bool reusedTopology,
        BrepValidationLevel level = BrepValidationLevel.Basic, BrepToleranceScope scope = BrepToleranceScope.Body,
        CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(body);
        cancellationToken.ThrowIfCancellationRequested();
        var pass = new Pass(this, level, scope, body.Tolerance);
        var report = body.CheckBrepCore(level, scope, cancellationToken, pass);
        cancellationToken.ThrowIfCancellationRequested();
        if (report.IsValid && report.Findings.Count == 0 && pass.Seen.Count <= Capacity)
        {
            lock (_gate)
            {
                if (_clean.Count > Capacity - pass.Seen.Count)
                    _clean.Clear();
                _clean.UnionWith(pass.Seen);
                if (pass.NewReading is { } reading)
                    Volatile.Write(ref _topology, new(new(body), reading));
            }
        }
        reusedTopology = pass.ReusedTopology;
        reusedPlanarSupports = pass.Hits;
        return report;
    }

    internal sealed class Pass(BrepValidationMemo memo, BrepValidationLevel level, BrepToleranceScope scope, double tolerance)
    {
        internal readonly HashSet<UInt128> Seen = [];
        internal int Hits { get; private set; }

        internal bool ReusedTopology { get; private set; }
        internal long[]? NewReading { get; private set; }

        internal BrepTopologyIssue[] CheckTopology(Brep body, CancellationToken token)
        {
            var previous = Volatile.Read(ref memo._topology);
            if (previous is not null && previous.Body.TryGetTarget(out var origin) &&
                ReferenceEquals(body, origin) && body.CaptureTopologyReading(token, previous.Fields) is not null)
            {
                ReusedTopology = true;
                return [];
            }

            var start = body.CaptureTopologyReading(token);
            var issues = body.CheckTopology(token);
            if (issues.Length == 0 && start is not null && body.CaptureTopologyReading(token, start) is not null)
                NewReading = start;
            return issues;
        }

        internal bool HasCleanPlane(PlanarSurface3d plane, Bounds2d domain, BSplineSurface net)
        {
            // Avoid hashing an unbounded net merely to reuse two corner evaluations.
            if (net.ControlPoints.Length > 512 || net.GetContentId() is not UInt128 netId)
                return false;
            var d = new GeometryContentDigest();
            d.WriteWord(0x504c414e45); // PlanarSurface3d.CheckGeometry, not the face or its trims.
            d.WriteWord((ulong)level);
            d.WriteWord((ulong)scope);
            d.WriteDouble(tolerance);
            d.WriteDouble(plane.Origin.X);
            d.WriteDouble(plane.Origin.Y);
            d.WriteDouble(plane.Origin.Z);
            d.WriteDouble(plane.AxisU.X);
            d.WriteDouble(plane.AxisU.Y);
            d.WriteDouble(plane.AxisU.Z);
            d.WriteDouble(plane.AxisV.X);
            d.WriteDouble(plane.AxisV.Y);
            d.WriteDouble(plane.AxisV.Z);
            d.WriteDouble(domain.Min.X);
            d.WriteDouble(domain.Min.Y);
            d.WriteDouble(domain.Max.X);
            d.WriteDouble(domain.Max.Y);
            d.WriteWord((ulong)(netId >> 64));
            d.WriteWord(unchecked((ulong)netId));
            var id = d.Finish();
            Seen.Add(id);
            lock (memo._gate)
            {
                if (!memo._clean.Contains(id))
                    return false;
                Hits++;
                return true;
            }
        }
    }
}
