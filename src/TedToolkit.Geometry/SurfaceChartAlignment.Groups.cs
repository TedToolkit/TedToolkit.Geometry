// Adapts turn_about_axes and turn_tubes in SolidCore's solidcore-step/src/assembly/frames.rs. See NOTICE.

namespace TedToolkit.Geometry;

public static partial class SurfaceChartAlignment
{
    /// <summary>Rephases the charts that would otherwise span five quarters.</summary>
    /// <param name="faces">The analytic faces and their measured rectangles, in face index order.</param>
    /// <param name="sharedEdges">The circular edges and the faces that use them.</param>
    /// <param name="tolerance">The finite nonnegative model distance for aligning axes and snapping quarter lines.</param>
    /// <returns>Faces in the original index order with their labels and rectangles expressed in the selected charts.</returns>
    /// <remarks>
    /// Coaxial faces sharing a circle turn together where possible. Incompatible turnable charts are aligned independently.
    /// A group joined to a placed revolution keeps its sweep phases. Tube charts prefer a phase compatible with adjacent sweep grids.
    /// </remarks>
    /// <exception cref="ArgumentException">A circular edge has an invalid incidence list or face index.</exception>
    public static AnalyticFaceChart[] Align(IReadOnlyList<AnalyticFaceChart> faces, IReadOnlyList<SharedCircularEdge> sharedEdges,
        double tolerance = 0)
    {
        ArgumentNullException.ThrowIfNull(faces);
        ArgumentNullException.ThrowIfNull(sharedEdges);
        ValidateTolerance(tolerance);
        var result = faces.ToArray();
        var frames = ReadFrames(result);
        var edgesAtFace = new List<int>?[result.Length];
        var parent = Enumerable.Range(0, result.Length).ToArray();
        for (var edgeIndex = 0; edgeIndex < sharedEdges.Count; edgeIndex++)
        {
            var edge = sharedEdges[edgeIndex];
            if (edge.Faces is null)
                throw new ArgumentException("Every shared edge requires an incidence list.", nameof(sharedEdges));
            var previous = -1;
            foreach (var index in edge.Faces.Distinct())
            {
                if (index < 0 || index >= result.Length)
                    throw new ArgumentException("A shared edge refers to an unknown face.", nameof(sharedEdges));
                (edgesAtFace[index] ??= []).Add(edgeIndex);
                if (frames[index] is not { } frame || !TryAlignOnFrame(edge.Circle, frame, tolerance, out _, out _))
                    continue;
                if (previous != -1)
                    parent[FindRoot(parent, previous)] = FindRoot(parent, index);
                previous = index;
            }
        }
        TurnSweepGroups(result, frames, parent, tolerance);
        TurnTubes(result, sharedEdges, edgesAtFace, tolerance);
        return result;
    }

    private static void TurnSweepGroups(AnalyticFaceChart[] faces, Frame3d?[] frames, int[] parent, double tolerance)
    {
        var spills = faces.Select(face => CountSweepQuarters(face, 0, tolerance) is > 4).ToArray();
        if (!spills.Contains(true))
            return;
        var groups = new Dictionary<int, List<int>>();
        for (var i = 0; i < faces.Length; i++)
        {
            if (frames[i] is null)
                continue;
            var root = FindRoot(parent, i);
            if (!groups.TryGetValue(root, out var group))
                groups.Add(root, group = []);
            group.Add(i);
        }
        foreach (var group in groups.Values)
        {
            if (!group.Any(i => spills[i]) || group.Any(i => faces[i].Label is RevolutionFaceLabel || !HasExtent(faces[i].Domain)))
                continue;
            var leadAxis = frames[group[0]]!.Value.ZAxis;
            var members = group.Select(i => (Index: i, Sign: Math.Sign(frames[i]!.Value.ZAxis.Dot(leadAxis)))).ToArray();
            var starts = members.Select(member => (member.Index, Angle: member.Sign * faces[member.Index].Domain.Min.X)).ToArray();
            var ends = members.Select(member => (member.Index, Angle: member.Sign * faces[member.Index].Domain.Max.X));
            double? common = null;
            foreach (var candidate in starts.Where(start => spills[start.Index]).Concat(starts).Concat(ends))
            {
                if (!members.All(member =>
                    CountSweepQuarters(faces[member.Index], member.Sign * candidate.Angle, tolerance) is <= 4))
                    continue;
                common = candidate.Angle;
                break;
            }
            if (common.HasValue)
            {
                foreach (var member in members)
                    faces[member.Index] = TurnSweep(faces[member.Index], member.Sign * common.Value);
                continue;
            }
            foreach (var index in group.Where(i => spills[i]))
            {
                var start = faces[index].Domain.Min.X;
                var end = faces[index].Domain.Max.X;
                if (CountSweepQuarters(faces[index], start, tolerance) is <= 4)
                    faces[index] = TurnSweep(faces[index], start);
                else if (CountSweepQuarters(faces[index], end, tolerance) is <= 4)
                    faces[index] = TurnSweep(faces[index], end);
            }
        }
    }

    private static bool HasExtent(Bounds2d extent) =>
        extent.Width > 0 && extent.Height > 0 && double.IsFinite(extent.Width) && double.IsFinite(extent.Height);

    private static void TurnTubes(AnalyticFaceChart[] faces, IReadOnlyList<SharedCircularEdge> sharedEdges,
        List<int>?[] edgesAtFace, double tolerance)
    {
        var frames = ReadFrames(faces);
        for (var i = 0; i < faces.Length; i++)
        {
            var face = faces[i];
            if (face.Label is not TorusFaceLabel torus || CountTubeQuarters(face, tolerance) is not > 4)
                continue;
            var begin = face.Domain.Min.Y;
            var end = face.Domain.Max.Y - Math.Tau;
            var turn = !Fits(TurnTube(torus, begin), i) && Fits(TurnTube(torus, end), i) ? end : begin;
            faces[i] = new(TurnTube(torus, turn),
                new(face.Domain.Min.X, face.Domain.Min.Y - turn, face.Domain.Max.X, face.Domain.Max.Y - turn));
        }

        bool Fits(TorusFaceLabel torus, int face)
        {
            if (edgesAtFace[face] is not { } indices)
                return true;
            foreach (var index in indices)
                foreach (var other in sharedEdges[index].Faces)
                    if (other != face && frames[other] is { } frame &&
                        TubeSharesGrid(sharedEdges[index].Circle, frame, torus, tolerance) == false)
                        return false;
            return true;
        }
    }

    private static Frame3d?[] ReadFrames(AnalyticFaceChart[] faces) =>
        faces.Select(face => TryGetFrame(face.Label, out var frame) ? frame : (Frame3d?)null).ToArray();

    private static int FindRoot(int[] parent, int index)
    {
        while (parent[index] != index)
        {
            parent[index] = parent[parent[index]];
            index = parent[index];
        }
        return index;
    }
}
