// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts Face::distance, distances, and the cycle in SolidCore's blend/blend_setback.rs.

namespace TedToolkit.Geometry;

internal sealed class SetbackFace
{
    internal SetbackFace(ISurface3d surface, Vector3d outwardNormal, bool materialInside = true)
    {
        if (surface is not (PlanarSurface3d or CylinderSurface3d or ConeSurface3d or SphereSurface3d))
            throw new ArgumentException("The setback requires a plane, cylinder, cone, or sphere.", nameof(surface));
        if (!outwardNormal.TryNormalizeDirection(out var unit))
            throw new ArgumentException("The outward normal at the setback vertex must be finite and nonzero.", nameof(outwardNormal));
        Surface = surface;
        DefinitionNormal = outwardNormal;
        OutwardNormal = unit;
        _side = materialInside ? 1 : -1;
    }

    private readonly double _side;
    internal ISurface3d Surface { get; }
    internal Vector3d DefinitionNormal { get; }
    internal Vector3d OutwardNormal { get; }
    internal double OrientOffset(double outwardDistance) => _side * outwardDistance;

    internal (double Distance, Vector3d Normal) GetSignedDistance(Point3d point)
    {
        switch (Surface)
        {
            case PlanarSurface3d plane:
                return (point.OffsetFrom(plane.Origin).Dot(OutwardNormal), OutwardNormal);
            case SphereSurface3d sphere:
                var radial = point.OffsetFrom(sphere.Frame.Origin);
                var length = radial.Length;
                return (_side * (length - sphere.Radius), length > 0 ? radial.Scale(_side / length) : default);
            case CylinderSurface3d cylinder:
                return GetRevolvedDistance(cylinder.Frame, cylinder.Radius, 0, point);
            case ConeSurface3d cone:
                return GetRevolvedDistance(cone.Frame, cone.RadiusAtOrigin, cone.Slope, point);
            default:
                throw new InvalidOperationException("The setback face has no signed distance rule.");
        }
    }

    private (double Distance, Vector3d Normal) GetRevolvedDistance(Frame3d frame, double radius, double slope, Point3d point)
    {
        var axis = frame.ZAxis;
        var offset = point.OffsetFrom(frame.Origin);
        var height = offset.Dot(axis);
        var radial = offset.Subtract(axis.Scale(height));
        var length = radial.Length;
        var cosine = 1 / Math.Sqrt(1 + slope * slope);
        var normal = length > 0 ? radial.Scale(cosine / length).Subtract(axis.Scale(slope * cosine)).Scale(_side) : default;
        return (_side * (length - (radius + slope * height)) * cosine, normal);
    }
}

internal readonly record struct SetbackEdge(Vector3d Away, double Radius, int FirstFace, int SecondFace);
internal readonly record struct SetbackDistances(double Minimum, double Default);
internal readonly record struct SetbackRound(BSplineSurface Surface, SurfaceParameterAxis Along, double End, bool CornerAbove);
internal sealed record SetbackEndSection(HomogeneousBSplineCurve Position, HomogeneousBSplineCurve First,
    HomogeneousBSplineCurve? Second);
internal readonly record struct SetbackCornerSide(int RoundIndex, int FaceIndex, bool Reversed, SetbackEndSection Section);

internal static partial class SetbackCorner
{
    internal static SetbackDistances[] GetDistances(ReadOnlySpan<SetbackFace> faces, ReadOnlySpan<SetbackEdge> edges)
    {
        var rail = new double[edges.Length];
        var away = new Vector3d[edges.Length];
        var incident = ReadIncidentEdges(faces.Length, edges);
        for (var i = 0; i < edges.Length; i++)
        {
            var edge = edges[i];
            if (!edge.Away.TryNormalizeDirection(out away[i]))
                throw new ArgumentException("The direction away from the vertex must be finite and nonzero.", nameof(edges));
            var cosine = faces[edge.FirstFace].OutwardNormal.Dot(faces[edge.SecondFace].OutwardNormal);
            rail[i] = edge.Radius * Math.Tan(.5 * Math.Acos(Math.Clamp(cosine, -1, 1)));
        }

        var least = new double[edges.Length];
        for (var f = 0; f < faces.Length; f++)
        {
            var (a, b) = incident[f];
            var cosine = Math.Clamp(away[a].Dot(away[b]), -1, 1);
            var sine = Math.Sqrt(1 - cosine * cosine);
            if (sine <= 1e-9)
                throw new ArgumentException("Two edges on a face run along one line.", nameof(edges));
            least[a] = Math.Max(least[a], (rail[b] + rail[a] * cosine) / sine);
            least[b] = Math.Max(least[b], (rail[a] + rail[b] * cosine) / sine);
        }

        return ApplyDistanceRule(edges, least);
    }

    private static SetbackDistances[] ApplyDistanceRule(ReadOnlySpan<SetbackEdge> edges, ReadOnlySpan<double> least)
    {
        var result = new SetbackDistances[edges.Length];
        for (var i = 0; i < result.Length; i++)
        {
            var radius = edges[i].Radius;
            var setback = Math.Max(1.5 * radius, least[i] + .25 * radius);
            if (!double.IsFinite(setback))
                throw new ArithmeticException("The setback distance exceeds the finite range.");
            result[i] = new(least[i], setback);
        }
        return result;
    }

    private static (int First, int Second)[] ReadIncidentEdges(int faces, ReadOnlySpan<SetbackEdge> edges)
    {
        var incident = new (int First, int Second)[faces];
        Array.Fill(incident, (-1, -1));
        for (var i = 0; i < edges.Length; i++)
        {
            var edge = edges[i];
            if (!(edge.Radius > 0 && double.IsFinite(edge.Radius)) ||
                (uint)edge.FirstFace >= faces || (uint)edge.SecondFace >= faces || edge.FirstFace == edge.SecondFace)
                throw new ArgumentException("An edge needs a positive radius and two distinct faces from the corner.", nameof(edges));
            Register(edge.FirstFace, i);
            Register(edge.SecondFace, i);
        }
        if (Array.Exists(incident, pair => pair.Second == -1))
            throw new ArgumentException("Each face must lie between exactly two rounded edges.", nameof(edges));
        return incident;

        void Register(int face, int edge)
        {
            ref var pair = ref incident[face];
            if (pair.First == -1)
                pair.First = edge;
            else if (pair.Second == -1)
                pair.Second = edge;
            else
                throw new ArgumentException("Each face must lie between exactly two rounded edges.", nameof(edges));
        }
    }

    internal static SetbackCornerSide[] ReadCycle(ReadOnlySpan<SetbackFace> faces, ReadOnlySpan<SetbackRound> rounds,
        int order, double tolerance, int? faceOrder = null)
    {
        if (order is not (1 or 2))
            throw new ArgumentOutOfRangeException(nameof(order));
        if (faceOrder.HasValue && (faceOrder.Value < 1 || faceOrder.Value > order))
            throw new ArgumentOutOfRangeException(nameof(faceOrder));
        if (!(tolerance > 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        var count = rounds.Length;
        if (count < 3 || faces.Length != count)
            throw new ArgumentException("A setback needs at least three rounds and as many faces.", nameof(rounds));

        var derivativeOrder = order;
        foreach (var face in faces)
            if (face.Surface is not PlanarSurface3d)
                derivativeOrder = 2;

        var contacts = new (int Start, int End)[count];
        var sections = new SetbackEndSection[count];
        for (var i = 0; i < count; i++)
        {
            var section = ReadEndSection(rounds[i], derivativeOrder);
            if (faceOrder < order)
                section = ReadGeometricSection(section, order);
            sections[i] = section;
            contacts[i] = (MatchFace(faces, section.Position.Evaluate(0), tolerance),
                MatchFace(faces, section.Position.Evaluate(1), tolerance));
        }

        var cycle = new SetbackCornerSide[count];
        var used = new bool[count];
        var round = 0;
        var faceAtStart = contacts[0].Start;
        var faceIndex = faceAtStart;
        var reversed = false;
        for (var i = 0; i < count; i++)
        {
            used[round] = true;
            cycle[i] = new(round, faceIndex, reversed, sections[round]);
            faceIndex = reversed ? contacts[round].Start : contacts[round].End;
            if (i == count - 1)
            {
                if (faceIndex != faceAtStart)
                    throw new ArgumentException("The rounds do not close face to face.", nameof(rounds));
                break;
            }

            var next = -1;
            for (var j = 0; j < count; j++)
            {
                if (used[j] || (contacts[j].Start != faceIndex && contacts[j].End != faceIndex))
                    continue;
                if (next != -1)
                    throw new ArgumentException("A face lies between more than two of the rounds.", nameof(rounds));
                next = j;
            }
            if (next == -1)
                throw new ArgumentException("The rounds do not close face to face.", nameof(rounds));
            round = next;
            reversed = contacts[round].End == faceIndex;
        }
        return cycle;
    }

    private static int MatchFace(ReadOnlySpan<SetbackFace> faces, Point3d point, double tolerance)
    {
        var match = -1;
        for (var f = 0; f < faces.Length; f++)
        {
            if (!(Math.Abs(faces[f].GetSignedDistance(point).Distance) <= tolerance))
                continue;
            if (match != -1)
                throw new ArgumentException("A round's rail lies on two of the faces.", nameof(faces));
            match = f;
        }
        return match >= 0 ? match : throw new ArgumentException("A round's rail lies on none of the faces.", nameof(faces));
    }
}
