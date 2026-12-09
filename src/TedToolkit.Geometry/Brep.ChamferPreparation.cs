// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the single-edge sizing and fold margin in SolidCore's blend/fillet_executive/session/two_offsets.rs.

using System.Diagnostics.CodeAnalysis;
using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>A chamfer pick with its dimensions measured from a named support.</summary>
/// <param name="Edge">The sharp edge in the source snapshot.</param>
/// <param name="FirstSupport">The face along which the first dimension is measured.</param>
/// <param name="Size">The dimensions before measuring the reference wedge.</param>
public readonly record struct BrepChamferRequest(BrepEdgeId Edge, BrepFaceId FirstSupport, ChamferSize Size);

/// <summary>The chamfer dimensions and the unsigned normal offsets that locate its rails.</summary>
/// <param name="Edge">The source edge receiving the chamfer.</param>
/// <param name="FirstSupport">The face along which the first distance or angle is given.</param>
/// <param name="SecondSupport">The other incident face.</param>
/// <param name="FirstNormalOffset">The normal offset from the first face in model units.</param>
/// <param name="SecondNormalOffset">The normal offset from the other face in model units.</param>
/// <param name="Definition">The sizes at the measured reference wedge. A knife edge has no wedge definition.</param>
public readonly record struct BrepChamferPreparation(BrepEdgeId Edge, BrepFaceId FirstSupport, BrepFaceId SecondSupport, double FirstNormalOffset,
    double SecondNormalOffset, ExactChamfer? Definition);

/// <summary>Represents the angle refusal at a selected chamfer edge with a known reference wedge.</summary>
/// <param name="Edge">The selected edge in the input snapshot.</param>
/// <param name="FirstSupport">The selected incident face from which the angle is measured.</param>
/// <param name="RequestedAngleRadians">The requested chord angle in radians.</param>
/// <param name="ExclusiveUpperBoundRadians">The wedge's open upper bound on the chord angle in radians.</param>
public readonly record struct BrepChamferAngleTooLargeRefusal(BrepEdgeId Edge, BrepFaceId FirstSupport,
    double RequestedAngleRadians, double ExclusiveUpperBoundRadians);

public sealed partial class Brep
{
    /// <summary>Resolves one edge's chamfer dimensions to two normal offsets.</summary>
    /// <param name="edge">The selected edge between two distinct incident faces.</param>
    /// <param name="firstSupport">The face along which the first distance or angle is measured.</param>
    /// <param name="size">The requested pair of setbacks, distance and angle, or chord length.</param>
    /// <param name="preparation">The measured definition and offsets in the named support order on success.</param>
    /// <returns>True when the requests admit positive offsets at a usable reference wedge.</returns>
    /// <remarks>Continuation across seam vertices affects the measured wedge. Use <see cref="TryPrepareChamfers"/>
    /// to retrieve the offsets of the continuation edges as well.</remarks>
    /// <exception cref="ArgumentNullException">The size is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">An ID is outside the snapshot.</exception>
    public bool TryPrepareChamfer(BrepEdgeId edge, BrepFaceId firstSupport, ChamferSize size, out BrepChamferPreparation preparation) =>
        TryPrepareChamferCore(edge, firstSupport, size, classifyAngleRefusal: false, out preparation, out _);

    /// <summary>Resolves a chamfer size and reports when its angle reaches the reference wedge's upper bound.</summary>
    /// <param name="edge">The selected edge between two distinct incident faces.</param>
    /// <param name="firstSupport">The face along which the first distance or angle is measured.</param>
    /// <param name="size">The requested pair of setbacks, distance and angle, or chord length.</param>
    /// <param name="preparation">The measured definition and offsets in named support order on success, otherwise the default value.</param>
    /// <param name="refusal">The angle refusal, or <see langword="null"/> on success or for any other failure.</param>
    /// <returns>True when the request admits positive offsets at a usable reference wedge.</returns>
    /// <remarks>The angle diagnostic covers a distance-and-angle request on a single edge between two planar supports without seam continuation.</remarks>
    /// <exception cref="ArgumentNullException">The size is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">An ID is outside the snapshot.</exception>
    public bool TryPrepareChamfer(BrepEdgeId edge, BrepFaceId firstSupport, ChamferSize size,
        out BrepChamferPreparation preparation, out BrepChamferAngleTooLargeRefusal? refusal) =>
        TryPrepareChamferCore(edge, firstSupport, size, classifyAngleRefusal: true, out preparation, out refusal);

    private bool TryPrepareChamferCore(BrepEdgeId edge, BrepFaceId firstSupport, ChamferSize size, bool classifyAngleRefusal,
        out BrepChamferPreparation preparation, out BrepChamferAngleTooLargeRefusal? refusal)
    {
        ArgumentNullException.ThrowIfNull(size);
        preparation = default;
        if (!TryPrepareChamfersCore([new(edge, firstSupport, size)], classifyAngleRefusal, out var all, out refusal, default))
            return false;
        preparation = all[0];
        return true;
    }

    /// <summary>Resolves chamfer dimensions together for the picked edges and their continuation across seams.</summary>
    /// <param name="requests">Distinct picks, each with its own dimensions and named support.</param>
    /// <param name="preparations">The offsets in named support order. Picks retain their order and seam continuations follow discovery order.</param>
    /// <param name="cancellationToken">A token that cancels the topology and wedge searches.</param>
    /// <returns>True when all selected sizes admit positive offsets on the prepared edges.</returns>
    /// <remarks>Equal requests on a tangent chain share a reference wedge. Planar pairs keep their own wedge.
    /// On a curved chain without planar pairs, the reference wedge may increase to prevent a setback from folding.
    /// At a knife edge, a request for equal setbacks supplies both offsets without a wedge definition.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">An edge or face ID is outside the snapshot.</exception>
    /// <exception cref="OperationCanceledException">The token requested cancellation.</exception>
    public bool TryPrepareChamfers(ReadOnlySpan<BrepChamferRequest> requests, out ImmutableArray<BrepChamferPreparation> preparations,
        CancellationToken cancellationToken = default) =>
        TryPrepareChamfersCore(requests, classifyAngleRefusal: false, out preparations, out _, cancellationToken);

    private bool TryPrepareChamfersCore(ReadOnlySpan<BrepChamferRequest> requests, bool classifyAngleRefusal,
        out ImmutableArray<BrepChamferPreparation> preparations, out BrepChamferAngleTooLargeRefusal? refusal,
        CancellationToken cancellationToken)
    {
        const double knifeAngle = Math.PI / 360;
        const double tangency = Math.PI / 18;
        cancellationToken.ThrowIfCancellationRequested();
        preparations = [];
        refusal = null;
        if (requests.IsEmpty)
            return false;
        var entries = new List<ChamferWedge>(requests.Length);
        var picks = new Dictionary<BrepEdgeId, int>();
        foreach (var request in requests)
        {
            if ((uint)request.Edge.Index >= (uint)Edges.Length || (uint)request.FirstSupport.Index >= (uint)Faces.Length)
                throw new ArgumentOutOfRangeException(nameof(requests));
            if (!AddRequest(request))
                return false;
        }
        var adjacent = IndexChamferVertices(cancellationToken);
        for (var i = 0; i < requests.Length; i++)
        {
            var source = entries[i];
            var edge = GetEdge(source.Edge);
            if (edge.StartVertex == edge.EndVertex)
                continue;
            foreach (var endpoint in new[] { edge.StartVertex, edge.EndVertex })
            {
                if (endpoint is not { } vertex)
                    continue;
                var current = source;
                for (var step = 0; step < 64; step++)
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    if (!TryFindChamferSeamContinuation(current, vertex, adjacent, tangency, out var next) || picks.ContainsKey(next))
                        break;
                    if (!AddRequest(new(next, source.First, source.Size)))
                        return false;
                    current = entries[^1];
                    var segment = GetEdge(next);
                    var far = segment.StartVertex == vertex ? segment.EndVertex : segment.StartVertex;
                    if (far is not { } last)
                        break;
                    vertex = last;
                }
            }
        }

        var roots = BuildChamferChains(entries, picks, adjacent, tangency, cancellationToken);
        var groups = entries.Select((entry, index) => (entry, index)).Where(item => item.entry.Wedge >= knifeAngle)
            .ToLookup(item => (roots[item.index], item.entry.Size), item => item.entry);
        var resolved = ImmutableArray.CreateBuilder<BrepChamferPreparation>(entries.Count);
        var adjusted = new Dictionary<(int Chain, ChamferSize Size), double>();
        try
        {
            for (var i = 0; i < entries.Count; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var entry = entries[i];
                if (entry.Wedge < knifeAngle)
                {
                    if (entry.Size.KnifeOffset is not { } offset)
                        return false;
                    resolved.Add(new(entry.Edge, entry.First, entry.Second, offset, offset, null));
                    continue;
                }
                var wedge = entry.Wedge;
                if (!entry.BetweenPlanes)
                {
                    var key = (roots[i], entry.Size);
                    var group = groups[key];
                    var anchor = ReadChamferChainAnchor(group);
                    if (anchor.HasValue)
                        wedge = double.IsNaN(anchor.Value) ? wedge : anchor.Value;
                    else if (!adjusted.TryGetValue(key, out wedge))
                    {
                        if (!TryMeasureCurvedChamferChain(group, entry.Size, cancellationToken, out wedge))
                            return false;
                        adjusted.Add(key, wedge);
                    }
                }
                var measured = entry.Size.MeasureAt(wedge);
                if (classifyAngleRefusal && entries.Count == 1 && entry.BetweenPlanes && measured is AngledChamfer angle &&
                    wedge is > 0 and < Math.PI && angle.AngleRadians + wedge >= Math.PI)
                {
                    refusal = new(entry.Edge, entry.First, angle.AngleRadians, Math.PI - wedge);
                    return false;
                }
                var offsets = measured.GetNormalOffsets();
                resolved.Add(new(entry.Edge, entry.First, entry.Second, offsets.First, offsets.Second, measured));
            }
            preparations = resolved.MoveToImmutable();
            return true;
        }
        catch (InvalidOperationException)
        {
            return false;
        }

        bool AddRequest(BrepChamferRequest request)
        {
            if (request.Size is null || !picks.TryAdd(request.Edge, entries.Count) || !TryGetChamferSupports(request.Edge, out var supports) ||
                request.FirstSupport != supports.First && request.FirstSupport != supports.Second)
                return false;
            var second = request.FirstSupport == supports.First ? supports.Second : supports.First;
            var planar = GetFace(request.FirstSupport).Plane is not null && GetFace(second).Plane is not null;
            entries.Add(new(request.Edge, request.FirstSupport, second, request.Size, supports.WedgeAngleRadians, planar));
            return true;
        }
    }

    /// <summary>Constructs the straight-section chamfer surface from the two supports of one source edge.</summary>
    /// <param name="edge">The selected edge between the support faces.</param>
    /// <param name="firstSupport">The face receiving the first dimension and supplying the rail at V = 0.</param>
    /// <param name="size">The requested chamfer dimensions.</param>
    /// <param name="surface">The evaluable chamfer definition on success.</param>
    /// <param name="tolerance">The finite positive contact tolerance in model units.</param>
    /// <returns>True when the offset intersection and its contact rails can be followed across the edge.</returns>
    /// <remarks>The edge remains in the original snapshot. Knife-edge preparation gives offsets without a regular wedge surface.</remarks>
    /// <exception cref="ArgumentNullException">The size is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">An ID or the tolerance is invalid.</exception>
    public bool TryCreateChamferSurface(BrepEdgeId edge, BrepFaceId firstSupport, ChamferSize size,
        [NotNullWhen(true)] out ChamferSurface3d? surface, double tolerance = 1e-9)
    {
        if (!(tolerance > 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        surface = null;
        if (!TryPrepareChamfer(edge, firstSupport, size, out var prepared) || prepared.Definition is not { } definition)
            return false;
        var firstInRadialOrder = GetRadialEdgeUses(edge)[0].Face == firstSupport;
        var a = prepared.FirstNormalOffset;
        var b = prepared.SecondNormalOffset;
        return TryTraceEdgeOffsetSpine(edge, firstInRadialOrder ? a : b, firstInRadialOrder ? b : a, out var trace, tolerance) &&
            trace.TryCreateChamferDefinition(definition, firstInRadialOrder, out surface);
    }

    private static double? ReadChamferChainAnchor(IEnumerable<ChamferWedge> group)
    {
        double? anchor = null;
        const double roundoff = 64 * 2.2204460492503131e-16;
        foreach (var entry in group)
        {
            if (!entry.BetweenPlanes)
                continue;
            if (anchor is { } angle && Math.Abs(angle - entry.Wedge) > roundoff / Math.Sin(entry.Wedge))
                return double.NaN;
            anchor ??= entry.Wedge;
        }
        return anchor;
    }

    private bool TryMeasureCurvedChamferChain(IEnumerable<ChamferWedge> group, ChamferSize size, CancellationToken cancellationToken,
        out double wedge)
    {
        wedge = group.Min(entry => entry.Wedge);
        var (a, b) = size.MeasureAt(wedge).GetSetbacks();
        if (a == b)
            return true;
        var zone = group.Max(entry => GetEdge(entry.Edge).Tolerance);
        var gap = Math.Max(64 * (double.BitIncrement(1) - 1), zone / (a + b));
        var widest = wedge;
        foreach (var entry in group)
        {
            if (!TryBoundChamferWedge(entry.Edge, gap, out var bound, cancellationToken))
                return false;
            widest = Math.Max(widest, bound.MaximumAngleRadians);
        }
        wedge = UnfoldChamferWedge(wedge, a, b, widest, 1000 * zone);
        return true;
    }

    private static double UnfoldChamferWedge(double narrowest, double first, double second, double widest, double margin)
    {
        var (sine, cosine) = Math.SinCos(widest);
        var upperCosine = Math.Min(MaximumCosine(first, second), MaximumCosine(second, first));
        return Math.Max(narrowest, Math.Min(widest, Math.Acos(Math.Clamp(upperCosine, -1, 1))));

        double MaximumCosine(double a, double b)
        {
            var across = b + a * cosine;
            return across > 0 ? (a + b * cosine - margin * sine) / across : 1;
        }
    }
}
