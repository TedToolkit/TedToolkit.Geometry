// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts cad-geom/src/symmetry.rs::CircularAxis and feature-forms/src/symmetry.rs
// (rederive, validate_record, validate_reflection, mirror_face_selection, constrain).

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

/// <summary>A checked, one-sector rotation of an oriented quad cage with stable control indices.</summary>
/// <remarks>The correspondence belongs to the given topology. Rebind after a topology change.
/// A fixed control projects onto the axis. The remaining controls occur in full cycles.</remarks>
public sealed partial class FormCircularSymmetry3d
{
    private const double PartnerTolerance = 2e-6;
    private readonly int[] _partners;
    private readonly int[] _faceImages;

    private FormCircularSymmetry3d(Point3d point, Vector3d direction, int sectors, int[] partners, int[] faceImages)
    {
        Point = point;
        Direction = direction;
        Sectors = sectors;
        _partners = partners;
        _faceImages = faceImages;
    }

    /// <summary>The point on the rotation axis nearest the world origin.</summary>
    public Point3d Point { get; }

    /// <summary>The unit direction defining a positive right-handed turn.</summary>
    public Vector3d Direction { get; }

    /// <summary>The number of equal sectors around the axis.</summary>
    public int Sectors { get; }

    /// <summary>The destination of each control after a positive one-sector turn, in source index order.</summary>
    public ReadOnlySpan<int> Partners => _partners;

    /// <summary>Checks a saved circular correspondence against the cage geometry and oriented quad cycles.</summary>
    /// <param name="cage">The uncreased control cage to bind.</param>
    /// <param name="point">A point on the rotation axis.</param>
    /// <param name="direction">The axis direction, with finite length above 1e-9.</param>
    /// <param name="sectors">The order of the rotation, from 2 through 64.</param>
    /// <param name="partners">One partner per control, indexed in the source cage.</param>
    /// <param name="symmetry">The checked correspondence on success, otherwise null.</param>
    /// <returns>Whether the cycles close after one step or a full turn, every position agrees within
    /// 2e-6 and each face turns onto a face with matching winding.</returns>
    public static bool TryCreate(FormControlCage3d cage, Point3d point, Vector3d direction, int sectors,
        ReadOnlySpan<int> partners, [NotNullWhen(true)] out FormCircularSymmetry3d? symmetry)
    {
        ArgumentNullException.ThrowIfNull(cage);
        symmetry = null;
        return partners.Length == cage.Controls.Length &&
            TryBind(cage, point, direction, sectors, partners.ToArray(), out symmetry);
    }

    /// <summary>Rediscovers one-step partners after editing a cage that already repeats around an axis.</summary>
    /// <param name="cage">The uncreased control cage to bind.</param>
    /// <param name="point">A point on the rotation axis.</param>
    /// <param name="direction">The axis direction, with finite length above 1e-9.</param>
    /// <param name="sectors">The order of the rotation, from 2 through 64.</param>
    /// <param name="symmetry">The checked correspondence on success, otherwise null.</param>
    /// <returns>Whether the cage admits the repeated positions and oriented face cycles.</returns>
    /// <remarks>The nearest control within 2e-6 wins, using the lower index on a tie. Coincident
    /// controls and tolerance cells containing more than 32 controls are refused.</remarks>
    public static bool TryDerive(FormControlCage3d cage, Point3d point, Vector3d direction, int sectors,
        [NotNullWhen(true)] out FormCircularSymmetry3d? symmetry)
    {
        ArgumentNullException.ThrowIfNull(cage);
        return TryBind(cage, point, direction, sectors, null, out symmetry);
    }

    /// <summary>Lists a control and each successive copy once, in turn order.</summary>
    /// <exception cref="ArgumentOutOfRangeException">The index is outside this cage.</exception>
    public int[] GetOrbit(int index)
    {
        if ((uint)index >= (uint)_partners.Length)
            throw new ArgumentOutOfRangeException(nameof(index));
        var orbit = new int[_partners[index] == index ? 1 : Sectors];
        for (var i = 0; i < orbit.Length; i++)
        {
            orbit[i] = index;
            index = _partners[index];
        }
        return orbit;
    }

    /// <summary>Expands a set of selected cage faces to all their copies.</summary>
    /// <param name="selection">Face indices in the bound cage. Repeated indices are allowed.</param>
    /// <param name="expanded">Distinct face indices in ascending order, or an empty array on refusal.</param>
    /// <returns>Whether all selected faces exist.</returns>
    public bool TryExpandFaceSelection(ReadOnlySpan<int> selection, out int[] expanded)
    {
        expanded = [];
        var faces = new SortedSet<int>();
        foreach (var face in selection)
        {
            if ((uint)face >= (uint)_faceImages.Length)
                return false;
            var id = face;
            while (faces.Add(id))
                id = _faceImages[id];
        }
        expanded = faces.ToArray();
        return true;
    }

    /// <summary>Constrains target positions for a control edit and generates targets for every copy.</summary>
    /// <param name="targets">Absolute target positions keyed by original control index. The last entry per index wins.</param>
    /// <param name="constrained">The touched orbits in increasing index order, or an empty array on refusal.</param>
    /// <returns>Whether the target indices exist and all intermediate and resulting positions are finite.</returns>
    /// <remarks>Targets on the same orbit meet at their mean after undoing the sector turns.
    /// Targets of fixed controls are projected onto the axis. Unselected orbits are omitted.</remarks>
    public bool TryConstrain(ReadOnlySpan<FormControlMove> targets, out FormControlMove[] constrained)
    {
        constrained = [];
        var authored = new SortedDictionary<int, Point3d>();
        foreach (var (index, position) in targets)
        {
            if ((uint)index >= (uint)_partners.Length || !position.IsFinite)
                return false;
            authored[index] = position;
        }

        var positions = new SortedDictionary<int, Point3d>();
        foreach (var (index, value) in authored)
        {
            if (_partners[index] == index)
            {
                var projected = Point.Along(Direction, Direction.Dot(value.OffsetFrom(Point)));
                if (!projected.IsFinite)
                    return false;
                positions[index] = projected;
                continue;
            }

            // constrain uses the greatest authored ID of each orbit as its local
            // frame. Visit its copies in turn order, even for unsorted input.
            var orbit = GetOrbit(index);
            if (orbit.Any(other => other > index && authored.ContainsKey(other)))
                continue;
            var sum = new Vector3d();
            var count = 0;
            for (var step = 0; step < orbit.Length; step++)
                if (authored.TryGetValue(orbit[step], out var target))
                {
                    var local = Turn(target, Sectors - step);
                    sum = sum.Add(local.OffsetFrom(default));
                    count++;
                }
            var mean = sum.Divide(count).AsPoint();
            for (var step = 0; step < orbit.Length; step++)
            {
                var next = Turn(mean, step);
                if (!next.IsFinite)
                    return false;
                positions.Add(orbit[step], next);
            }
        }
        constrained = positions.Select(pair => new FormControlMove(pair.Key, pair.Value)).ToArray();
        return true;
    }

    private Point3d Turn(Point3d point, int steps)
    {
        if (steps == 0 || steps == Sectors)
            return point;
        var v = point.OffsetFrom(Point);
        var (sin, cos) = Math.SinCos(Math.Tau * steps / Sectors);
        return Point.Along(v, cos).Along(Direction.Cross(v), sin).Along(Direction, Direction.Dot(v) * (1 - cos));
    }

    private static bool TryBind(FormControlCage3d cage, Point3d point, Vector3d direction, int sectors, int[]? supplied,
        [NotNullWhen(true)] out FormCircularSymmetry3d? symmetry)
    {
        symmetry = null;
        if (!TryReadAxis(cage, point, direction, sectors, out var nearest, out var unit))
            return false;
        var controls = cage.Controls;
        var partners = supplied ?? new int[controls.Length];
        var candidate = new FormCircularSymmetry3d(nearest, unit, sectors, partners, new int[cage.Faces.Length]);
        if (supplied is null && !candidate.FindPartners(controls))
            return false;
        if (!candidate.HasValidOrbits())
            return false;
        for (var i = 0; i < controls.Length; i++)
        {
            var image = candidate.Turn(controls[i], 1);
            if (!image.IsFinite || Math.Sqrt(image.OffsetFrom(controls[partners[i]]).LengthSquared) > PartnerTolerance)
                return false;
        }
        if (!candidate.MatchFaces(cage.Faces))
            return false;
        symmetry = candidate;
        return true;
    }

    private static bool TryReadAxis(FormControlCage3d cage, Point3d point, Vector3d direction, int sectors,
        out Point3d nearest, out Vector3d unit)
    {
        nearest = default;
        unit = default;
        var length = Math.Sqrt(direction.LengthSquared);
        if (sectors is < 2 or > 64 || !(double.IsFinite(length) && length > 1e-9))
            return false;
        unit = direction.Divide(length);
        nearest = point.Along(unit, -unit.Dot(point.OffsetFrom(default)));
        if (!nearest.IsFinite || cage.Faces.IsEmpty)
            return false;

        foreach (var control in cage.Controls)
            if (control.OffsetFrom(default).MaximumMagnitude > 100_000)
                return false;
        return true;
    }

    private bool HasValidOrbits()
    {
        var seen = new bool[_partners.Length];
        for (var start = 0; start < seen.Length; start++)
        {
            if (seen[start])
                continue;
            var id = start;
            var steps = 0;
            while ((uint)id < (uint)seen.Length && !seen[id])
            {
                seen[id] = true;
                id = _partners[id];
                steps++;
            }
            if (id != start || steps != 1 && steps != Sectors)
                return false;
        }
        return true;
    }

    private bool FindPartners(ReadOnlySpan<Point3d> controls)
    {
        static (long X, long Y, long Z) Key(Point3d p) =>
            ((long)Math.Floor(p.X / PartnerTolerance), (long)Math.Floor(p.Y / PartnerTolerance),
                (long)Math.Floor(p.Z / PartnerTolerance));

        var lookup = new Dictionary<(long, long, long), List<int>>();
        for (var i = 0; i < controls.Length; i++)
        {
            var key = Key(controls[i]);
            if (!lookup.TryGetValue(key, out var bucket))
                lookup.Add(key, bucket = []);
            if (bucket.Count >= 32)
                return false;
            foreach (var other in bucket)
                if (controls[other] == controls[i])
                    return false;
            bucket.Add(i);
        }
        for (var i = 0; i < controls.Length; i++)
        {
            var turned = Turn(controls[i], 1);
            if (!turned.IsFinite || turned.OffsetFrom(default).MaximumMagnitude > 100_001)
                return false;
            var (x, y, z) = Key(turned);
            var best = -1;
            var distance = double.PositiveInfinity;
            for (var dx = -1; dx <= 1; dx++)
                for (var dy = -1; dy <= 1; dy++)
                    for (var dz = -1; dz <= 1; dz++)
                        if (lookup.TryGetValue((x + dx, y + dy, z + dz), out var bucket))
                            foreach (var id in bucket)
                            {
                                var gap = Math.Sqrt(controls[id].OffsetFrom(turned).LengthSquared);
                                if (gap <= PartnerTolerance && (gap < distance || gap == distance && id < best))
                                    (best, distance) = (id, gap);
                            }
            if (best < 0)
                return false;
            _partners[i] = best;
        }
        return true;
    }

    private bool MatchFaces(ReadOnlySpan<CageQuad> faces)
    {
        var cycles = new Dictionary<CageQuad, int>();
        var unique = new HashSet<CageQuad>();
        var fans = new Dictionary<int, int>?[_partners.Length];
        Span<int> ids = stackalloc int[4];
        for (var i = 0; i < faces.Length; i++)
        {
            var quad = faces[i];
            for (var j = 0; j < 4; j++)
            {
                ids[j] = quad[j];
                var fan = fans[quad[j]] ??= [];
                if (fan.Count == 64 || !fan.TryAdd(quad[(j + 3) % 4], quad[(j + 1) % 4]))
                    return false;
            }
            ids.Sort();
            if (ids[0] == ids[1] || ids[1] == ids[2] || ids[2] == ids[3] ||
                !unique.Add(new(ids[0], ids[1], ids[2], ids[3])))
                return false;
            cycles.Add(Canonical(quad), i);
        }
        foreach (var fan in fans)
            if (fan is null || !Connected(fan))
                return false;

        for (var i = 0; i < faces.Length; i++)
        {
            var face = faces[i];
            var image = new CageQuad(_partners[face.A], _partners[face.B], _partners[face.C], _partners[face.D]);
            if (!cycles.TryGetValue(Canonical(image), out _faceImages[i]))
                return false;
        }
        return true;

        static CageQuad Canonical(CageQuad face)
        {
            var first = 0;
            for (var i = 1; i < 4; i++)
                if (face[i] < face[first])
                    first = i;
            return new(face[first], face[(first + 1) % 4], face[(first + 2) % 4], face[(first + 3) % 4]);
        }

        // Each oriented corner leads from one incident edge to the next.
        // A manifold vertex has one open fan or one complete cycle.
        static bool Connected(Dictionary<int, int> fan)
        {
            var ends = new HashSet<int>(fan.Values);
            if (ends.Count != fan.Count)
                return false;
            var first = fan.First().Key;
            var open = false;
            foreach (var edge in fan.Keys)
                if (!ends.Contains(edge))
                {
                    if (open)
                        return false;
                    first = edge;
                    open = true;
                }
            var at = first;
            for (var i = 0; i < fan.Count; i++)
                if ((i != 0 && at == first) || !fan.TryGetValue(at, out at))
                    return false;
            return open ? !fan.ContainsKey(at) : at == first;
        }
    }
}
