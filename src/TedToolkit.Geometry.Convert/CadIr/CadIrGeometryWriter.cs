// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts face-shell exchange in solidcore-cadir/src/write.rs and write/geometry.rs.

using System.Collections.Immutable;
using System.Text.Json;
using System.Text.Json.Nodes;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Record.CadIr;
using TedToolkit.Geometry.Record.Step;
using static TedToolkit.Geometry.Convert.CoordinateConversion;

namespace TedToolkit.Geometry.Convert.CadIr;

/// <summary>Represents a body and its namespace in a CADIR geometry document.</summary>
/// <param name="Record">The portable B-rep geometry and topology in millimeters.</param>
/// <param name="IdPrefix">The body's two-component CADIR identity prefix.</param>
/// <param name="Name">The optional name written on the body.</param>
public sealed record CadIrExportBody(BrepRecord Record, string IdPrefix, string? Name = null);

/// <summary>Writes portable B-rep geometry to CADIR.</summary>
public static partial class CadIrGeometryWriter
{
    /// <summary>Writes solid and sheet regions of one B-rep as a UTF-8 CADIR geometry document.</summary>
    /// <param name="record">The B-rep in millimeters with face shells on planes or spline surfaces.</param>
    /// <param name="idPrefix">Two nonempty, colon-separated CADIR identity components, such as <c>toolkit:part</c>.</param>
    /// <param name="name">The optional body name.</param>
    /// <returns>A complete CADIR geometry document with shared edge and vertex identities.</returns>
    /// <remarks>Writes bounded carriers, coedge order, and supported UV splines in the written face chart.
    /// Each attached wire edge belongs to one open face shell and contributes to sheet connectivity.</remarks>
    /// <exception cref="ArgumentNullException">The record or identity prefix is null.</exception>
    /// <exception cref="ArgumentException">The record or the identity prefix is invalid.</exception>
    /// <exception cref="NotSupportedException">A shell, trim, or carrier cannot be represented by this writer.</exception>
    public static byte[] WriteBody(BrepRecord record, string idPrefix, string? name = null) =>
        BuildBody(record, idPrefix, name).Serialize();

    private static DocumentWriter BuildBody(BrepRecord record, string idPrefix, string? name, bool preferV11Carriers = false)
    {
        ArgumentNullException.ThrowIfNull(record);
        ValidateIdPrefix(idPrefix);
        var document = new DocumentWriter(ReadBodyTolerance(record));
        AppendBody(document, record, idPrefix, name, preferV11Carriers);
        return document;
    }

    /// <summary>Writes the supplied B-reps as separate bodies in one UTF-8 CADIR geometry document.</summary>
    /// <param name="bodies">The nonempty list of bodies in document order. Each body has a distinct ordinal identity prefix.</param>
    /// <param name="documentLinearTolerance">The finite positive document linear tolerance in millimeters.</param>
    /// <returns>The complete CADIR geometry document.</returns>
    /// <remarks>Each body's faces carry its own tolerance floor. Explicit edge and vertex tolerances stay with their entities.
    /// Each attached wire edge belongs to one open face shell and contributes to sheet connectivity.</remarks>
    /// <exception cref="ArgumentNullException">A body has a null identity prefix.</exception>
    /// <exception cref="ArgumentOutOfRangeException"><paramref name="documentLinearTolerance"/> is invalid.</exception>
    /// <exception cref="ArgumentException">A body, record, or prefix is invalid, the list is empty, or prefixes repeat.</exception>
    /// <exception cref="NotSupportedException">A shell, trim, or carrier cannot be represented by this writer.</exception>
    public static byte[] WriteBodies(ReadOnlySpan<CadIrExportBody> bodies, double documentLinearTolerance = Brep.DefaultTolerance) =>
        BuildBodies(bodies, documentLinearTolerance).Serialize();

    private static DocumentWriter BuildBodies(ReadOnlySpan<CadIrExportBody> bodies, double documentLinearTolerance, bool preferV11Carriers = false)
    {
        if (!(documentLinearTolerance > 0 && double.IsFinite(documentLinearTolerance)))
            throw new ArgumentOutOfRangeException(nameof(documentLinearTolerance));
        if (bodies.IsEmpty)
            throw new ArgumentException("A CADIR document requires at least one body.", nameof(bodies));

        var prefixes = new HashSet<string>(StringComparer.Ordinal);
        foreach (var body in bodies)
        {
            if (body is null || body.Record is null)
                throw new ArgumentException("Each CADIR body requires a B-rep record.", nameof(bodies));
            ValidateIdPrefix(body.IdPrefix);
            if (!prefixes.Add(body.IdPrefix))
                throw new ArgumentException($"The CADIR identity prefix '{body.IdPrefix}' is repeated.", nameof(bodies));
        }

        var document = new DocumentWriter(documentLinearTolerance);
        foreach (var body in bodies)
            AppendBody(document, body.Record, body.IdPrefix, body.Name, preferV11Carriers);
        return document;
    }

    private static void ValidateIdPrefix(string idPrefix)
    {
        ArgumentNullException.ThrowIfNull(idPrefix);
        var separator = idPrefix.IndexOf(':');
        if (separator <= 0 || separator == idPrefix.Length - 1 || idPrefix.LastIndexOf(':') != separator ||
            idPrefix.Contains('#') || idPrefix.Any(char.IsWhiteSpace))
            throw new ArgumentException("A CADIR prefix requires nonempty format and scope components.", nameof(idPrefix));
    }

    private static double ReadBodyTolerance(BrepRecord record) =>
        record.Tolerance is > 0 and var tolerance ? tolerance : Brep.DefaultTolerance;

    private static void AppendBody(DocumentWriter document, BrepRecord record, string idPrefix, string? name,
        bool preferV11Carriers)
    {
        var layout = CreateFaceLayout(record);
        if (layout.Bodies.IsEmpty)
            throw new NotSupportedException("CADIR output requires at least one solid or sheet region.");
        var hasScrewWalls = record.Faces.Any(face => face.ScrewSweep is not null);
        var screwBounds = hasScrewWalls ? new double[record.Faces.Length] : null;
        if (hasScrewWalls || record.Faces.Any(face => face.ProceduralBlend is not null ||
            face.SurfaceLabel is OffsetFaceDefinitionRecord))
        {
            var checkedBody = BrepConverter.ToKernel(record);
            if (screwBounds is not null)
                for (var i = 0; i < record.Faces.Length; i++)
                {
                    if (record.Faces[i].ScrewSweep is null)
                        continue;
                    var wall = checkedBody.GetFace(new(i)).ScrewSweepDefinition
                        ?? throw new ArgumentException($"The CADIR screw deviation on face {i} could not be certified.", nameof(record));
                    screwBounds[i] = wall.FormDeviationBound;
                }
        }
        var solids = layout.Bodies.Where(body => body.Shells[0].IsClosed)
            .Select(body => body.Shells.Select(shell => shell.ShellIndex).ToImmutableArray()).ToImmutableArray();
        var openShells = layout.Bodies.Where(body => !body.Shells[0].IsClosed).Select(body => body.Shells[0].ShellIndex).ToArray();
        var sheets = GroupConnectedSheets(record, openShells);
        var kind = solids.IsEmpty ? "sheet" : sheets.IsEmpty ? "solid" : "general";
        ImmutableArray<ImmutableArray<int>> regions = [.. solids, .. sheets];
        var patch = kind == "sheet" && regions is [[var patchShell]] && record.Shells[patchShell].WireEdges.IsEmpty
            ? ReadTorusPatch(record, document.LinearTolerance) ?? ReadCircularRuledPatch(record, document.LinearTolerance) ??
                ReadSpherePatch(record, document.LinearTolerance)
            : null;
        if (patch is not null && !ReadsAnalyticPatch(record, idPrefix, screwBounds, document.LinearTolerance, regions, name, patch))
            patch = null;
        var wholeTorus = kind == "solid" && regions is [[var shell]] ?
            ReadWholeTorus(record, shell, document.LinearTolerance) : null;
        if (wholeTorus is not null && !ReadsWholeTorus(record, idPrefix, document.LinearTolerance, regions, name, wholeTorus))
            wholeTorus = null;
        var wholeCylinders = ImmutableArray.CreateBuilder<WholeCylinder>();
        if (preferV11Carriers)
        {
            foreach (var solid in solids)
            {
                if (solid is [var materialShell] &&
                    ReadWholeCylinderShell(record, materialShell, document.LinearTolerance) is { } cylinder &&
                    ReadsWholeCylinder(record, idPrefix, document.LinearTolerance, [solid], name, cylinder))
                    wholeCylinders.Add(PreferNamedCylinderEnds(record, idPrefix, document.LinearTolerance, [solid], name, cylinder));
            }
        }
        else if (kind == "solid" && regions is [[var cylinderShell]] &&
            ReadWholeCylinder(record, cylinderShell, document.LinearTolerance) is { } legacyCylinder &&
            ReadsWholeCylinder(record, idPrefix, document.LinearTolerance, regions, name, legacyCylinder))
            wholeCylinders.Add(legacyCylinder);
        var wholeCone = kind == "solid" && regions is [[var coneShell]]
            ? ReadWholeCone(record, coneShell, document.LinearTolerance) : null;
        if (wholeCone is not null && !ReadsWholeCone(record, idPrefix, document.LinearTolerance, regions, name, wholeCone))
            wholeCone = null;
        var storedBand = kind == "sheet" && regions is [[var bandShell]] && record.Shells[bandShell].WireEdges.IsEmpty
            ? ReadStoredConeBand(record, document.LinearTolerance)
            : null;
        if (storedBand is { } band && !ReadsStoredConeBand(record, idPrefix, document.LinearTolerance, regions, name, band))
            storedBand = null;
        new BodyWriter(record, idPrefix, screwBounds, document, patch, wholeTorus, wholeCylinders.ToImmutable(), wholeCone, storedBand)
            .Append(regions, kind, name);
    }

    private static StepBrepExportModel CreateFaceLayout(BrepRecord record)
    {
        if (record.Shells.IsDefaultOrEmpty || !record.Shells.Any(shell => shell is not null && !shell.WireEdges.IsDefaultOrEmpty))
            return StepBrepExportModel.Create(record);

        var layout = StepBrepExportModel.CreateFaceLayoutWithAttachedWires(record);
        var openShells = layout.Bodies.Where(body => !body.Shells[0].IsClosed)
            .Select(body => body.Shells[0].ShellIndex).ToHashSet();
        var owned = new HashSet<int>();
        for (var i = 0; i < record.Shells.Length; i++)
        {
            var wires = record.Shells[i].WireEdges;
            if (wires.IsEmpty)
                continue;
            if (!openShells.Contains(i))
                throw new NotSupportedException($"CADIR shell {i} must be an open face shell to own attached wire edges.");
            foreach (var edge in wires)
                if (!owned.Add(edge))
                    throw new ArgumentException($"CADIR wire edge {edge} requires exactly one shell member occurrence.", nameof(record));
        }
        return layout;
    }

    private sealed partial class DocumentWriter(double linearTolerance)
    {
        internal double LinearTolerance => linearTolerance;
        internal JsonArray Bodies { get; } = new();
        internal JsonArray Regions { get; } = new();
        internal JsonArray Shells { get; } = new();
        internal JsonArray Faces { get; } = new();
        internal JsonArray Loops { get; } = new();
        internal JsonArray Coedges { get; } = new();
        internal JsonArray Edges { get; } = new();
        internal JsonArray Vertices { get; } = new();
        internal JsonArray Points { get; } = new();
        internal JsonArray Surfaces { get; } = new();
        internal JsonArray Curves { get; } = new();
        internal JsonArray Pcurves { get; } = new();

        internal byte[] Serialize()
        {
            var model = new JsonObject
            {
                ["bodies"] = Bodies, ["regions"] = Regions, ["shells"] = Shells, ["faces"] = Faces,
                ["loops"] = Loops, ["coedges"] = Coedges, ["edges"] = Edges, ["vertices"] = Vertices,
                ["points"] = Points, ["surfaces"] = Surfaces, ["curves"] = Curves, ["pcurves"] = Pcurves, ["subds"] = new JsonArray(),
            };
            return JsonSerializer.SerializeToUtf8Bytes(new JsonObject
            {
                ["ir_version"] = CadIrGeometryModel.WireVersion, ["decode_depth"] = "geometry",
                ["units"] = new JsonObject { ["length"] = "millimeter" },
                ["tolerances"] = new JsonObject { ["linear"] = linearTolerance, ["angular"] = 1e-10 },
                ["model"] = model, ["native"] = new JsonObject(),
            });
        }
    }

    private sealed partial class BodyWriter(BrepRecord record, string prefix, double[]? screwBounds, DocumentWriter document,
        AnalyticPatch? analyticPatch, WholeTorus? wholeTorus = null, ImmutableArray<WholeCylinder> wholeCylinders = default,
        WholeCone? wholeCone = null, CircularBand? storedBand = null)
    {
        private readonly Dictionary<int, WholeCylinder> _cylinderWalls = wholeCylinders.IsDefaultOrEmpty
            ? [] : wholeCylinders.ToDictionary(cylinder => cylinder.Face);
        private readonly Dictionary<int, NamedCylinderEnd> _cylinderCaps = wholeCylinders.IsDefaultOrEmpty
            ? [] : wholeCylinders.SelectMany(cylinder => cylinder.NamedEnds).ToDictionary(end => end.Face);
        private readonly Dictionary<int, NamedCylinderEnd> _cylinderRims = wholeCylinders.IsDefaultOrEmpty
            ? [] : wholeCylinders.SelectMany(cylinder => cylinder.NamedEnds).ToDictionary(end => end.Edge);
        private readonly HashSet<int> _vertices = [];
        private readonly Dictionary<int, WrittenEdge> _edges = [];
        private readonly Dictionary<int, NamedLineCandidate> _namedLines = [];
        private readonly Dictionary<int, NamedConicCandidate> _namedConics = [];
        private readonly HashSet<int> _faces = [];
        private readonly Dictionary<int, List<JsonObject>> _radial = [];
        private readonly double _tolerance = ReadBodyTolerance(record);

        internal void Append(ImmutableArray<ImmutableArray<int>> regions, string kind, string? name)
        {
            var bodyId = Id("body", 0);
            var cylinderTables = PrepareCylindricalEllipse(kind, regions);
            var regionIds = new JsonArray();
            for (var i = 0; i < regions.Length; i++)
            {
                var regionId = Id("region", i);
                regionIds.Add(regionId);
                var shells = new JsonArray();
                foreach (var shell in regions[i])
                    shells.Add(WriteShell(shell, regionId));
                document.Regions.Add(new JsonObject { ["id"] = regionId, ["body"] = bodyId, ["shells"] = shells });
            }

            foreach (var ring in _radial.Values)
            {
                if (ring.Count != 2 && (kind == "solid" || ring.Count != 1))
                    throw new NotSupportedException("The CADIR edge must have one or two face occurrences.");
                for (var i = 0; i < ring.Count; i++)
                    ring[i]["radial_next"] = ring[(i + 1) % ring.Count]["id"]!.GetValue<string>();
            }
            var body = new JsonObject { ["id"] = bodyId, ["kind"] = kind, ["regions"] = regionIds };
            if (name is not null)
                body["name"] = name;
            document.Bodies.Add(body);
            if (cylinderTables is not null && _sharedCylindricalEllipseEdge is null)
                CheckCylindricalEllipse(cylinderTables);

            foreach (var candidate in _namedLines.Values)
                candidate.Apply();
            foreach (var (index, candidate) in _namedConics)
                if (index != _sharedCylindricalEllipseEdge)
                    candidate.Apply();
            if (cylinderTables is not null && _sharedCylindricalEllipseEdge is int shared &&
                _namedConics.TryGetValue(shared, out var ellipse) &&
                ellipse.CanReadCylindricalSheet(document.CopyAppendedBody(cylinderTables), _sharedPlaneUseCount))
                ellipse.Apply();
        }

        private string WriteShell(int index, string region)
        {
            var id = Id("shell", index);
            var members = new JsonArray();
            var faceIds = new HashSet<int>();
            var shell = record.Shells[index];
            foreach (var use in shell.Faces)
                if (faceIds.Add(use.Face))
                    members.Add(new JsonObject { ["kind"] = "face", ["id"] = WriteFace(use, id) });
            foreach (var edge in shell.WireEdges)
                members.Add(new JsonObject { ["kind"] = "wire_edge", ["id"] = WriteEdge(edge).Id });
            document.Shells.Add(new JsonObject { ["id"] = id, ["region"] = region, ["members"] = members });
            return id;
        }

        private string WriteFace(FaceUseRecord use, string shell)
        {
            if (!_faces.Add(use.Face))
                throw new NotSupportedException($"CADIR face {use.Face} requires a single shell occurrence.");
            var face = record.Faces[use.Face];
            var faceTolerance = Math.Max(Math.Max(_tolerance, face.Tolerance), ReadFaceDeviation(face, screwBounds?[use.Face] ?? 0));
            var id = Id("face", use.Face);
            var surface = Id("surface", use.Face);
            JsonObject surfaceGeometry;
            JsonObject faceLoops;
            var reverse = use.IsReversed;
            if (TryDescribeWholeSphere(record, face, _tolerance) is { } sphere)
            {
                var frame = sphere.Surface.Frame;
                surfaceGeometry = new()
                {
                    ["kind"] = "sphere", ["center"] = Coordinate(Write(frame.Origin)), ["axis"] = Coordinate(Write(frame.ZAxis)),
                    ["ref_direction"] = Coordinate(Write(frame.XAxis)), ["radius"] = sphere.Surface.Radius,
                };
                var poles = new JsonArray(
                    WritePointLoop(Id("loop", FormattableString.Invariant($"{use.Face}.0")), id, sphere.FirstPole),
                    WritePointLoop(Id("loop", FormattableString.Invariant($"{use.Face}.1")), id, sphere.SecondPole));
                faceLoops = new() { ["classification"] = "unspecified", ["loops"] = poles };
                reverse ^= sphere.ReversesNormal;
            }
            else if (wholeCone is { } cone && use.Face == cone.Face)
            {
                surfaceGeometry = cone.WriteSurface();
                var outer = WriteRing(use, 0, face.Loops[0], id, new(1, 0, 0, 1), null);
                faceLoops = new() { ["classification"] = "classified", ["outer"] = outer, ["inner"] = new JsonArray() };
            }
            else if (TryDescribeCirclePoleCap(record, face, _tolerance) is { } cap)
            {
                surfaceGeometry = cap.Geometry;
                var rimLoop = WriteRimLoop(use, 0, id, cap.Rim, cap.ReversesRim);
                var poleLoop = WritePointLoop(Id("loop", FormattableString.Invariant($"{use.Face}.1")), id, cap.Pole);
                faceLoops = new() { ["classification"] = "classified", ["outer"] = rimLoop, ["inner"] = new JsonArray(poleLoop) };
            }
            else if (_cylinderWalls.TryGetValue(use.Face, out var cylinder))
            {
                surfaceGeometry = cylinder.WriteSurface();
                var outer = WriteRing(use, 0, face.Loops[0], id, new(1, 0, 0, 1), null);
                faceLoops = new() { ["classification"] = "classified", ["outer"] = outer, ["inner"] = new JsonArray() };
            }
            else if ((storedBand ?? TryDescribeCircularBand(record, face, _tolerance)) is { } band)
            {
                surfaceGeometry = band.Geometry;
                var rims = new JsonArray(WriteRimLoop(use, 0, id, band.Lower.Edge!.Value, band.Lower.IsReversed),
                    WriteRimLoop(use, 1, id, band.Upper.Edge!.Value, band.Upper.IsReversed));
                faceLoops = new() { ["classification"] = "unspecified", ["loops"] = rims };
            }
            else if (analyticPatch is not null || wholeTorus is not null)
            {
                surfaceGeometry = wholeTorus is not null ? wholeTorus.WriteSurface() : analyticPatch!.WriteSurface();
                var outer = WriteRing(use, 0, face.Loops[0], id, new(1, 0, 0, 1), null);
                faceLoops = new() { ["classification"] = "classified", ["outer"] = outer, ["inner"] = new JsonArray() };
            }
            else
            {
                var planar = face.Plane is { } plane ? SurfaceConverter.ReadPlane(plane) :
                    _cylinderCaps.GetValueOrDefault(use.Face)?.Plane;
                surfaceGeometry = WriteSurface(face, use.Face, planar, out var chart, out var planeFrame);
                if (faceTolerance > SurfaceParameterCurves.MaximumTolerance)
                    planeFrame = null;
                var outer = WriteRing(use, 0, face.Loops[0], id, chart, planeFrame);
                var inner = new JsonArray();
                for (var i = 1; i < face.Loops.Length; i++)
                    inner.Add(WriteRing(use, i, face.Loops[i], id, chart, planeFrame));
                faceLoops = new() { ["classification"] = "classified", ["outer"] = outer, ["inner"] = inner };
            }
            document.Surfaces.Add(new JsonObject { ["id"] = surface, ["geometry"] = surfaceGeometry });
            document.Faces.Add(new JsonObject
            {
                ["id"] = id, ["shell"] = shell, ["surface"] = surface, ["sense"] = Sense(reverse), ["loops"] = faceLoops,
                ["tolerance"] = faceTolerance,
            });
            return id;
        }

        private string WriteRing(FaceUseRecord side, int ordinal, int index, string face, UvChart chart, Frame3d? planeFrame)
        {
            var loop = record.Loops[index];
            var id = Id("loop", FormattableString.Invariant($"{side.Face}.{ordinal}"));
            if (loop.Vertex is int vertex)
                return WritePointLoop(id, face, vertex);

            string? preceding = null;
            for (var i = loop.Trims.Length - 1; i >= 0; i--)
            {
                var position = TrimPosition(i);
                if (loop.Trims[position].Edge.HasValue)
                {
                    preceding = Id("coedge", TrimKey(position));
                    break;
                }
            }
            if (preceding is null)
                throw new NotSupportedException($"CADIR face {side.Face} has a loop with no supported spatial edges.");

            var ring = new JsonArray();
            var anchors = new JsonArray();
            var anchored = new HashSet<(string After, int Vertex)>();
            _cylinderWalls.TryGetValue(side.Face, out var cylinderWall);
            for (var i = 0; i < loop.Trims.Length; i++)
            {
                var position = TrimPosition(i);
                var trim = loop.Trims[position];
                if (trim.Edge is not int edge)
                {
                    var pole = trim.SingularVertex!.Value;
                    if (anchored.Add((preceding, pole)))
                        anchors.Add(new JsonObject { ["after"] = preceding, ["vertex"] = WriteVertex(pole) });
                    continue;
                }
                var key = TrimKey(position);
                TrimRecord? wireTrim = trim;
                if (wholeTorus is not null)
                    wireTrim = wholeTorus.Trims[position];
                else if (analyticPatch is not null)
                    wireTrim = analyticPatch.Sides[edge].Trim;
                else if (cylinderWall is not null)
                    wireTrim = cylinderWall.Trims[position];
                else if (wholeCone is { } coneWall && side.Face == coneWall.Face)
                    wireTrim = coneWall.Trims[position];
                var cylinder = side.Face == _cylindricalFace &&
                    (_sharedCylindricalEllipseEdge is null || edge == _sharedCylindricalEllipseEdge) ? _openCylinderChart : null;
                var reverse = (wireTrim ?? trim).IsReversed ^ side.IsReversed;
                // Synthesized chart trims use their staged carrier clock.
                TrimIntervalRecord? spatialClock = wholeTorus is null && analyticPatch is null && ReferenceEquals(wireTrim, trim)
                    ? new(record.Edges[edge].Start, record.Edges[edge].End) : null;
                var certifiedRim = wireTrim is null && cylinderWall is not null && _cylinderRims.ContainsKey(edge);
                preceding = WriteCoedge(edge, key, id, reverse, wireTrim, chart, planeFrame, cylinder, spatialClock, certifiedRim);
                ring.Add(preceding);
            }
            var boundary = new JsonObject { ["kind"] = "ring", ["coedges"] = ring };
            if (anchors.Count > 0)
                boundary["vertex_uses"] = anchors;
            document.Loops.Add(new JsonObject { ["id"] = id, ["face"] = face, ["boundary"] = boundary });
            return id;

            int TrimPosition(int traversal) => side.IsReversed ? loop.Trims.Length - 1 - traversal : traversal;
            string TrimKey(int position) => FormattableString.Invariant($"{side.Face}.{ordinal}.{position}");
        }

        private string WriteCoedge(int edge, string key, string loop, bool reverse, TrimRecord? trim, UvChart chart,
            Frame3d? planeFrame = null, BSplineSurface? cylinder = null, TrimIntervalRecord? spatialClock = null,
            bool certifiedRim = false)
        {
            var id = Id("coedge", key);
            var carrier = WriteEdge(edge);
            var row = new JsonObject { ["id"] = id, ["owner_loop"] = loop, ["edge"] = carrier.Id, ["sense"] = Sense(reverse) };
            var pcurve = trim is null ? null : WritePcurve(trim, chart, carrier, spatialClock);
            if (trim is not null && pcurve is { } written)
            {
                var pcurveId = Id("pcurve", key);
                document.Pcurves.Add(new JsonObject { ["id"] = pcurveId, ["geometry"] = written.Geometry });
                var link = new JsonObject
                {
                    ["pcurve"] = pcurveId,
                    ["parameter_range"] = ParameterRange(written.Interval, reverse),
                };
                row["pcurves"] = new JsonArray(link);
                if (_namedLines.TryGetValue(edge, out var candidate))
                {
                    var remapped = WritePcurve(trim, chart, candidate.Range, spatialClock);
                    if (remapped is { } alternate && alternate.Geometry["knots"] is JsonArray mappedKnots &&
                        SameAffineKnots(written.Geometry["knots"]!.AsArray(), carrier, mappedKnots, candidate.Range))
                    {
                        alternate.Geometry.Remove("knots");
                        candidate.Pcurves.Add(new(link, written.Geometry, mappedKnots, alternate.Interval, reverse));
                    }
                    else
                        _namedLines.Remove(edge);
                }
            }
            if (!certifiedRim && _namedConics.TryGetValue(edge, out var conic) &&
                !(cylinder is not null
                    ? conic.AcceptsCylindricalCoedge(cylinder, trim, pcurve?.Geometry, carrier)
                    : conic.AcceptsCoedge(planeFrame, trim, pcurve?.Geometry, carrier, reverse)))
                _namedConics.Remove(edge);
            document.Coedges.Add(row);
            if (!_radial.TryGetValue(edge, out var uses))
                _radial.Add(edge, uses = []);
            uses.Add(row);
            return id;
        }

        private string WriteRimLoop(FaceUseRecord use, int ordinal, string face, int edge, bool reversesRim)
        {
            var loop = Id("loop", FormattableString.Invariant($"{use.Face}.{ordinal}"));
            var coedge = WriteCoedge(edge, FormattableString.Invariant($"{use.Face}.{ordinal}.0"), loop,
                reversesRim ^ use.IsReversed, null, default, certifiedRim: storedBand.HasValue);
            document.Loops.Add(new JsonObject
            {
                ["id"] = loop, ["face"] = face,
                ["boundary"] = new JsonObject { ["kind"] = "ring", ["coedges"] = new JsonArray(coedge) },
            });
            return loop;
        }

        private string WritePointLoop(string id, string face, int vertex)
        {
            document.Loops.Add(new JsonObject
            {
                ["id"] = id, ["face"] = face,
                ["boundary"] = new JsonObject { ["kind"] = "vertex", ["vertex"] = WriteVertex(vertex) },
            });
            return id;
        }

        private WrittenEdge WriteEdge(int index)
        {
            if (_edges.TryGetValue(index, out var existing))
                return existing;
            var id = Id("edge", index);
            var edge = wholeTorus?.Edges[index] ?? (analyticPatch is not null ? analyticPatch.Sides[index].Edge : record.Edges[index]);
            if (edge.StartVertex is not int start || edge.EndVertex is not int end)
                throw new NotSupportedException($"CADIR edge {index} requires both endpoints.");
            var tolerance = Math.Max(_tolerance, edge.Tolerance);
            // Analytic patch rulings already certify their decoded line endpoints and chart together.
            var (geometry, first, last) = edge.Curve is SegmentRecord segment
                ? WriteSegment(edge, segment, record.Vertices[start], record.Vertices[end], preserveAuthoredEndpoints: analyticPatch is null)
                : WriteCurve(edge, index, tolerance);
            if (!(last > first && double.IsFinite(last - first)))
                throw new NotSupportedException($"CADIR edge {index} requires a finite nonempty range.");
            var curve = Id("curve", index);
            var curveRow = new JsonObject { ["id"] = curve, ["geometry"] = geometry };
            document.Curves.Add(curveRow);
            var edgeCarrier = new JsonObject { ["curve"] = curve, ["param_range"] = new JsonArray(first, last) };
            var row = new JsonObject
            {
                ["id"] = id, ["start"] = WriteVertex(start), ["end"] = WriteVertex(end),
                ["carrier"] = edgeCarrier,
            };
            if (edge.Tolerance > 0)
                row["tolerance"] = edge.Tolerance;
            document.Edges.Add(row);
            var written = new WrittenEdge(id, first, last);
            _edges.Add(index, written);
            var circleEdge = _cylinderRims.TryGetValue(index, out var named)
                ? edge with { CurveLabel = named.Circle } : edge;
            if (TryWriteAffineNamedLine(edge, record.Vertices[start].Point, record.Vertices[end].Point) is { } line)
                _namedLines.Add(index, new(new(id, line.First, line.Last), line.Geometry, edgeCarrier, curveRow));
            else if ((TryWriteNamedCircle(circleEdge, record.Vertices[start].Point, record.Vertices[end].Point,
                          _tolerance, id, edgeCarrier, curveRow, storedBand.HasValue) ??
                      TryWriteNamedEllipse(edge, record.Vertices[start].Point, record.Vertices[end].Point,
                          _tolerance, id, edgeCarrier, curveRow)) is { } conic)
                _namedConics.Add(index, conic);
            return written;
        }

        private string WriteVertex(int index)
        {
            var id = Id("vertex", index);
            if (!_vertices.Add(index))
                return id;
            var point = Id("point", index);
            var vertex = record.Vertices[index];
            document.Points.Add(new JsonObject { ["id"] = point, ["position"] = Coordinate(vertex.Point) });
            var row = new JsonObject { ["id"] = id, ["point"] = point };
            if (vertex.Tolerance > 0)
                row["tolerance"] = vertex.Tolerance;
            document.Vertices.Add(row);
            return id;
        }

        private string Id(string kind, int index) => Id(kind, index.ToString(System.Globalization.CultureInfo.InvariantCulture));
        private string Id(string kind, string key) => $"{prefix}:{kind}#{key}";
    }

    private static ImmutableArray<ImmutableArray<int>> GroupConnectedSheets(BrepRecord record, int[] openShells)
    {
        var parents = Enumerable.Range(0, openShells.Length).ToArray();
        var vertexOwners = new Dictionary<int, int>();
        for (var i = 0; i < openShells.Length; i++)
        {
            var shell = record.Shells[openShells[i]];
            foreach (var edge in shell.WireEdges)
                JoinEdge(edge, i);
            foreach (var face in shell.Faces)
                foreach (var loopIndex in record.Faces[face.Face].Loops)
                {
                    var loop = record.Loops[loopIndex];
                    if (loop.Vertex is int vertex)
                        Join(vertex, i);
                    foreach (var trim in loop.Trims)
                    {
                        if (trim.Edge is int edgeIndex)
                            JoinEdge(edgeIndex, i);
                        if (trim.SingularVertex is int pole)
                            Join(pole, i);
                    }
                }
        }

        return [.. Enumerable.Range(0, openShells.Length).GroupBy(Root)
            .Select(group => group.Select(index => openShells[index]).ToImmutableArray())];

        void JoinEdge(int index, int sheet)
        {
            var edge = record.Edges[index];
            Join(edge.StartVertex!.Value, sheet);
            Join(edge.EndVertex!.Value, sheet);
        }

        void Join(int vertex, int sheet)
        {
            if (vertexOwners.TryAdd(vertex, sheet))
                return;
            var first = Root(vertexOwners[vertex]);
            var current = Root(sheet);
            parents[Math.Max(first, current)] = Math.Min(first, current);
        }

        int Root(int sheet)
        {
            while (parents[sheet] != sheet)
            {
                parents[sheet] = parents[parents[sheet]];
                sheet = parents[sheet];
            }
            return sheet;
        }
    }

    private readonly record struct WrittenEdge(string Id, double First, double Last);

    private readonly record struct RemappedPcurve(JsonObject Link, JsonObject Geometry, JsonArray Knots,
        TrimIntervalRecord Interval, bool Reversed);

    private sealed class NamedLineCandidate(WrittenEdge range, JsonObject geometry, JsonObject edgeCarrier, JsonObject curveRow)
    {
        internal WrittenEdge Range => range;
        internal List<RemappedPcurve> Pcurves { get; } = [];

        // This edge keeps its original carrier until every emitted coedge accepts the new parameterization.
        internal void Apply()
        {
            curveRow["geometry"] = geometry;
            edgeCarrier["param_range"] = ParameterRange(range, reverse: false);
            foreach (var (link, pcurve, knots, interval, reversed) in Pcurves)
            {
                pcurve["knots"] = knots;
                link["parameter_range"] = ParameterRange(interval, reversed);
            }
        }
    }

    private static JsonArray ParameterRange(WrittenEdge edge, bool reverse) =>
        ParameterRange(new TrimIntervalRecord(edge.First, edge.Last), reverse);

    private static JsonArray ParameterRange(TrimIntervalRecord interval, bool reverse) =>
        reverse ? new(interval.End, interval.Start) : new(interval.Start, interval.End);

    private static bool SameAffineKnots(JsonArray original, WrittenEdge source, JsonArray remapped, WrittenEdge target)
    {
        if (original.Count != remapped.Count)
            return false;
        var (sourceWidth, sourceWidthError) = FloatingPointExpansion.AddWithResidual(source.Last, -source.First);
        var (targetWidth, targetWidthError) = FloatingPointExpansion.AddWithResidual(target.Last, -target.First);
        for (var i = 0; i < original.Count; i++)
        {
            var sourceKnot = original[i]!.GetValue<double>();
            var targetKnot = remapped[i]!.GetValue<double>();
            if ((sourceKnot == source.First && targetKnot == target.First) ||
                (sourceKnot == source.Last && targetKnot == target.Last))
                continue;

            // Strict knot order alone cannot prove that an interior knot retained its relative position.
            var (sourceOffset, sourceError) = FloatingPointExpansion.AddWithResidual(sourceKnot, -source.First);
            var (targetOffset, targetError) = FloatingPointExpansion.AddWithResidual(targetKnot, -target.First);
            if (sourceWidthError != 0 || targetWidthError != 0 || sourceError != 0 || targetError != 0 ||
                !FloatingPointExpansion.TryProduct(sourceOffset, targetWidth, out var expected) ||
                !FloatingPointExpansion.TryProduct(targetOffset, sourceWidth, out var actual) ||
                !expected.AsSpan().SequenceEqual(actual))
                return false;
        }
        return true;
    }

    private static (JsonObject Geometry, double First, double Last)? TryWriteAffineNamedLine(EdgeRecord edge,
        Coordinate3 startVertex, Coordinate3 endVertex)
    {
        if (edge.CurveLabel is not SegmentRecord label || edge.Curve is not SplineCurveRecord { Degree: 1 } spline ||
            spline.Controls.Length != 2 || !spline.Weights.IsDefaultOrEmpty)
            return null;

        var origin = Read(label.Start);
        var lineEnd = Read(label.End);
        if (!lineEnd.OffsetFrom(origin).TryNormalizeDirection(out var direction))
            return null;
        var start = Read(startVertex);
        var end = Read(endVertex);
        var first = start.GetSignedProjection(origin, direction);
        var last = end.GetSignedProjection(origin, direction);
        if (last < first)
        {
            origin = lineEnd;
            direction = direction.Scale(-1);
            first = start.GetSignedProjection(origin, direction);
            last = end.GetSignedProjection(origin, direction);
        }
        if (!(last > first && double.IsFinite(last - first)))
            return null;

        // Use the reader's endpoint calculation, including rounding at the line origin.
        var decodedStart = origin.Along(direction, first);
        var decodedEnd = origin.Along(direction, last);
        if (!decodedStart.IsFinite || !decodedEnd.IsFinite || decodedStart == decodedEnd ||
            decodedStart != start || decodedEnd != end)
            return null;

        // Equal ordered endpoints preserve the affine carrier without using any incident face tolerance.
        try
        {
            var source = BrepConverter.ReadCurve(spline);
            if (source.Evaluate(edge.Start, SplineKnotSide.Right) != decodedStart ||
                source.Evaluate(edge.End, SplineKnotSide.Left) != decodedEnd)
                return null;
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException)
        {
            return null;
        }

        return (new JsonObject
        {
            ["kind"] = "line", ["origin"] = Coordinate(Write(origin)), ["direction"] = Coordinate(Write(direction)),
        }, first, last);
    }

    private static (JsonObject Geometry, double First, double Last) WriteSegment(EdgeRecord edge, SegmentRecord segment,
        VertexRecord startVertex, VertexRecord endVertex, bool preserveAuthoredEndpoints)
    {
        var source = new LineSegment3d(Read(segment.Start), Read(segment.End));
        var delta = source.End.OffsetFrom(source.Start);
        var length = delta.Length;
        if (!(length > 0 && double.IsFinite(length)))
            throw new NotSupportedException("A CADIR carrier frame requires finite nonzero axes.");
        var direction = delta.Divide(length);
        var first = edge.Start * length;
        var last = edge.End * length;
        if (preserveAuthoredEndpoints)
        {
            var start = source.Evaluate(edge.Start);
            var end = source.Evaluate(edge.End);
            var decodedStart = source.Start.Along(direction, first);
            var decodedEnd = source.Start.Along(direction, last);
            // The line reader reconstructs a clamped affine span from these two evaluated wire endpoints.
            if (start.IsFinite && end.IsFinite && start != end &&
                (decodedStart == decodedEnd || !FitsEndpoint(decodedStart, start, startVertex) || !FitsEndpoint(decodedEnd, end, endVertex)))
            {
                // Clamp the authored active span at the same scaled parameters used for its incident pcurves.
                var poles = new JsonArray(Coordinate(Write(start)), Coordinate(Write(end)));
                return (SplineGeometry(1, [first, first, last, last], poles, "polynomial"), first, last);
            }
        }
        return (new JsonObject
        {
            ["kind"] = "line", ["origin"] = Coordinate(segment.Start), ["direction"] = Coordinate(Write(direction)),
        }, first, last);

        bool FitsEndpoint(Point3d decoded, Point3d authored, VertexRecord vertex)
        {
            if (decoded == authored)
                return true;
            var reach = edge.Tolerance + vertex.Tolerance;
            if (!(reach > 0 && double.IsFinite(reach) && decoded.IsFinite))
                return false;
            var point = new RoundedVector3d(decoded);
            return (point - new RoundedVector3d(authored)).ScaledLength().High <= reach &&
                   (point - new RoundedVector3d(Read(vertex.Point))).ScaledLength().High <= reach;
        }
    }

    private static (JsonObject Geometry, double First, double Last) WriteCurve(EdgeRecord edge, int index, double tolerance)
    {
        if (edge.Curve is SplineCurveRecord spline)
        {
            var poles = new JsonArray();
            for (var i = 0; i < spline.Controls.Length; i++)
                poles.Add(Pole(spline.Controls[i], spline.Weights, i));
            return (SplineGeometry(spline.Degree, spline.Knots, poles, PoleForm(spline.Weights)), edge.Start, edge.End);
        }
        if (edge.Curve is PolylineRecord polyline)
        {
            var splineForm = new Polyline3d(Read(polyline.Points)).ToBSplineCurve();
            var poles = new JsonArray();
            foreach (var point in splineForm.ControlPoints)
                poles.Add(Coordinate(Write(point)));
            return (SplineGeometry(splineForm.Degree, [.. splineForm.Knots], poles, "polynomial"), edge.Start, edge.End);
        }
        if (edge.Curve is HomogeneousSplineCurveRecord homogeneous)
        {
            var poles = new JsonArray();
            foreach (var control in homogeneous.Controls)
            {
                var w = control.Weight;
                var n = control.Numerator;
                var point = new Coordinate3(n.X / w, n.Y / w, n.Z / w);
                if (!(w > 0 && point.IsFinite))
                    throw new NotSupportedException($"CADIR edge {index} requires positive weights and finite Cartesian poles.");
                poles.Add(new JsonObject { ["point"] = Coordinate(point), ["weight"] = w });
            }
            return (SplineGeometry(homogeneous.Degree, homogeneous.Knots, poles, "rational"), edge.Start, edge.End);
        }
        if (edge.Curve is CircleRecord circle)
        {
            var frame = ReadFrame(circle.Center, circle.XAxis, circle.YAxis);
            var geometry = new JsonObject
            {
                ["kind"] = "circle", ["center"] = Coordinate(circle.Center), ["axis"] = Coordinate(Write(frame.ZAxis)),
                ["ref_direction"] = Coordinate(Write(frame.XAxis)), ["radius"] = circle.Radius,
            };
            return WriteConic(geometry, edge, 0, circle.Radius, tolerance);
        }
        if (edge.Curve is EllipseRecord ellipse)
        {
            var frame = ReadFrame(ellipse.Center, ellipse.XAxis, ellipse.YAxis);
            var swap = ellipse.XRadius < ellipse.YRadius;
            var major = Math.Max(ellipse.XRadius, ellipse.YRadius);
            var geometry = new JsonObject
            {
                ["kind"] = "ellipse", ["center"] = Coordinate(ellipse.Center), ["axis"] = Coordinate(Write(frame.ZAxis)),
                ["major_direction"] = Coordinate(Write(swap ? frame.YAxis : frame.XAxis)),
                ["major_radius"] = major, ["minor_radius"] = Math.Min(ellipse.XRadius, ellipse.YRadius),
            };
            return WriteConic(geometry, edge, swap ? -Math.PI / 2 : 0, major, tolerance);
        }
        throw new NotSupportedException($"CADIR edge {index} has no supported exact curve carrier.");
    }

    private static JsonObject SplineGeometry(int degree, ImmutableArray<double> knots, JsonArray poles, string poleForm) => new()
    {
        ["kind"] = "nurbs", ["degree"] = degree, ["knots"] = Knots(knots), ["periodic"] = false,
        ["poles"] = new JsonObject { ["form"] = poleForm, ["points"] = poles },
    };

    private static (JsonObject Geometry, double First, double Last) WriteConic(JsonObject geometry, EdgeRecord edge,
        double phase, double radius, double tolerance)
    {
        var start = edge.Start + phase;
        var turns = -Math.Floor(start / Math.Tau) * Math.Tau;
        var first = start + turns;
        var last = (edge.End + phase) + turns;
        // Changing the phase or the turn must preserve the two topological endpoints.
        const double epsilon = 2.220446049250313e-16;
        var perturbation = 4 * epsilon * (Math.Abs(turns) + Math.Abs(phase) + Math.Max(Math.Abs(first), Math.Abs(last)));
        if (!(first >= 0 && first < Math.Tau && last > first) ||
            ((turns != 0 || phase != 0) && !(perturbation * radius <= tolerance)))
            throw new NotSupportedException("The CADIR conic range cannot be reduced to its first turn within tolerance.");
        return (geometry, first, last);
    }

    private static JsonObject WriteSurface(FaceRecord face, int index, PlanarSurface3d? planar, out UvChart chart,
        out Frame3d? planeFrame)
    {
        if (planar is not null)
        {
            if (!Frame3d.TryCreateOrthonormal(planar.Origin, planar.AxisU, planar.AxisV, out var frame))
                throw new NotSupportedException($"CADIR face {index} has an invalid plane frame.");
            planeFrame = frame;
            chart = new(planar.AxisU.Dot(frame.XAxis), planar.AxisV.Dot(frame.XAxis),
                planar.AxisU.Dot(frame.YAxis), planar.AxisV.Dot(frame.YAxis));
            return new JsonObject
            {
                ["kind"] = "plane", ["origin"] = Coordinate(Write(planar.Origin)),
                ["normal"] = Coordinate(Write(frame.ZAxis)), ["u_axis"] = Coordinate(Write(frame.XAxis)),
            };
        }
        planeFrame = null;
        chart = new(1, 0, 0, 1);
        if (face.Surface is not { } spline)
            throw new NotSupportedException($"CADIR face {index} has no supported exact surface carrier.");
        var rows = new JsonArray();
        var countV = spline.KnotsV.Length - spline.DegreeV - 1;
        for (var first = 0; first < spline.Controls.Length; first += countV)
        {
            var row = new JsonArray();
            for (var v = first; v < first + countV; v++)
                row.Add(Pole(spline.Controls[v], spline.Weights, v));
            rows.Add(row);
        }
        return new JsonObject
        {
            ["kind"] = "nurbs", ["u_degree"] = spline.DegreeU, ["v_degree"] = spline.DegreeV,
            ["u_knots"] = Knots(spline.KnotsU), ["v_knots"] = Knots(spline.KnotsV), ["u_periodic"] = false, ["v_periodic"] = false,
            ["poles"] = new JsonObject { ["form"] = PoleForm(spline.Weights), ["rows"] = rows },
        };
    }

    private static double ReadFaceDeviation(FaceRecord face, double screwBound)
    {
        var bound = Math.Max(face.ProceduralBlend?.FormDeviationBound ?? 0, screwBound);
        if (face.SurfaceLabel is not OffsetFaceDefinitionRecord offset)
            return bound;
        if (offset.Basis is ProceduralBlendSurfaceRecord or ProceduralBlendDefinitionRecord)
            throw new NotSupportedException("CADIR cannot carry the definition-relative deviation of an offset of a blend.");
        return Math.Max(bound, offset.FormDeviationBound);
    }

    private static string Sense(bool reversed) => reversed ? "reversed" : "forward";
    private static string PoleForm(ImmutableArray<double> weights) => weights.IsDefaultOrEmpty ? "polynomial" : "rational";
    private static JsonArray Knots(ImmutableArray<double> knots) => new(knots.Select(knot => (JsonNode?)JsonValue.Create(knot)).ToArray());

    private static JsonObject Pole(Coordinate3 point, ImmutableArray<double> weights, int index) =>
        weights.IsDefaultOrEmpty ? Coordinate(point) : new() { ["point"] = Coordinate(point), ["weight"] = weights[index] };

    private static JsonObject Coordinate(Coordinate3 point) => new() { ["x"] = point.X, ["y"] = point.Y, ["z"] = point.Z };
}
