// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the next-map chain and concat_evals in SolidCore's surface/volume.

namespace TedToolkit.Geometry;

public abstract partial class VolumeMap3d
{
    internal int MapCount => this is ComposedVolumeMap chain ? chain.LogicalMapCount : 1;
    internal ReadOnlySpan<StoredStage> StoredStages => this is ComposedVolumeMap chain ? chain.AuthoredStages : [];

    internal readonly record struct StoredStage(VolumeMap3d Map, Transform3d? Orientation);

    /// <summary>Maps a model-space position and calculates partials with respect to the model-space input coordinates.</summary>
    /// <param name="point">A finite model-space position.</param>
    /// <param name="maxTotalOrder">The maximum total differentiation order, from zero through three.</param>
    /// <param name="derivatives">The packed destination described by <see cref="EvaluateDerivatives"/>.</param>
    /// <returns>The mapped position. Extra destination entries are left untouched.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The requested order is unsupported.</exception>
    /// <exception cref="ArgumentException">The point is nonfinite or the destination is too short.</exception>
    /// <exception cref="ArithmeticException">The position or a derivative is nonfinite or undefined.</exception>
    public Point3d MapDerivatives(Point3d point, int maxTotalOrder, Span<Vector3d> derivatives)
    {
        var count = ValidateDerivativeRequest(maxTotalOrder, derivatives);
        Span<Vector3d> outer = stackalloc Vector3d[MaximumPartials];
        var position = EvaluateDerivatives(ReadProjectionPoint(point), maxTotalOrder, outer);
        if (count == 0)
            return position;

        Span<Vector3d> identity = stackalloc Vector3d[MaximumPartials];
        identity.Clear();
        identity[VolumeDerivativeJet.Index(maxTotalOrder, 0)] = new(1, 0, 0);
        identity[VolumeDerivativeJet.Index(maxTotalOrder, 1)] = new(0, 1, 0);
        identity[VolumeDerivativeJet.Index(maxTotalOrder, 2)] = new(0, 0, 1);
        Span<Vector3d> result = stackalloc Vector3d[MaximumPartials];
        new VolumeDerivativeJet(maxTotalOrder, outer, Frame).ComposeVolume(identity, result);
        CopyFinitePartials(result[..count], derivatives);
        return position;
    }

    /// <summary>Creates an immutable composition that applies this map followed by the next map.</summary>
    /// <param name="next">The map that consumes the first map's model-space output.</param>
    /// <returns>The composition, with the first map's parameter coordinates and frame.</returns>
    /// <exception cref="ArgumentNullException">The next map is null.</exception>
    /// <exception cref="ArgumentException">The composition would exceed 33 maps, including its first map.</exception>
    public VolumeMap3d Then(VolumeMap3d next)
    {
        ArgumentNullException.ThrowIfNull(next);
        ReadOnlySpan<VolumeMap3d> first = this is ComposedVolumeMap chain ? chain.Maps : [this];
        ReadOnlySpan<VolumeMap3d> following = next is ComposedVolumeMap other ? other.Maps : [next];
        var count = MapCount + next.MapCount;
        if (count > GeometryNesting.MaximumDepth + 1)
            throw new ArgumentException("The composition exceeds the volume map nesting limit.", nameof(next));
        return new ComposedVolumeMap([.. first, .. following], count, []);
    }

    // The stored nesting budget counts each authored NextMap node once, including its orientation.
    internal static VolumeMap3d FromStoredSequence(StoredStage[] stored, VolumeInputSpace inputSpace)
    {
        if (stored.Length == 1 && stored[0].Orientation is null)
            return stored[0].Map;
        var sequence = new List<VolumeMap3d>(stored.Length * 3);
        foreach (var (map, orientation) in stored)
        {
            if (orientation is { } frame && inputSpace == VolumeInputSpace.Model)
            {
                // Native RefreshInvOrientMap retains the original transform when inversion fails.
                var inputMap = frame.TryInvert(out var inverse) ? inverse : frame;
                sequence.Add(new AffineVolume(inputMap));
            }
            sequence.Add(map);
            if (orientation is { } placed)
                sequence.Add(new AffineVolume(placed));
            inputSpace = VolumeInputSpace.Model;
        }
        return new ComposedVolumeMap([.. sequence], stored.Length, stored);
    }

    private sealed class ComposedVolumeMap(VolumeMap3d[] maps, int logicalMapCount, StoredStage[] stored)
        : VolumeMap3d(maps[0].Frame)
    {
        internal VolumeMap3d[] Maps { get; } = maps;
        internal int LogicalMapCount { get; } = logicalMapCount;
        internal StoredStage[] AuthoredStages { get; } = stored;

        public override Bounds3d ParameterDomain => Maps[0].ParameterDomain;

        public override bool ContainsParameters(Point3d parameters)
        {
            for (var i = 0; i < Maps.Length - 1; i++)
            {
                var map = Maps[i];
                if (!map.ContainsParameters(parameters))
                    return false;
                parameters = Maps[i + 1].ReadProjectionPoint(map.Evaluate(parameters));
            }
            return Maps[^1].ContainsParameters(parameters);
        }

        private protected override VolumeImageBounds EvaluateImageBounds(VolumeIntervalBox parameters)
        {
            var image = Maps[0].EvaluateImageBounds(parameters);
            foreach (var map in Maps.AsSpan(1))
            {
                var (u, v, w) = image.Oriented.Basis;
                var local = VolumeIntervalBox.Decode(image.Oriented.Intervals).ChangeCoordinates(
                    map.Frame.ToLocal(u), map.Frame.ToLocal(v), map.Frame.ToLocal(w), map.Frame.ToLocal(default(Point3d)));
                image = map.EvaluateImageBounds(local);
            }
            return image;
        }

        public override Point3d[] GetInverseParameterGuesses(Point3d point)
        {
            const int maxCandidates = 1 << 16;
            Point3d[] sites = [point];
            for (var i = Maps.Length - 1; i >= 0; i--)
            {
                var candidates = new List<Point3d>();
                var distinct = new HashSet<Point3d>();
                var map = Maps[i];
                foreach (var site in sites)
                foreach (var candidate in map.GetInverseParameterGuesses(site))
                {
                    var location = i == 0 ? candidate : map.Frame.ToWorld(candidate);
                    if (!location.IsFinite)
                        throw new ArithmeticException("An inverse volume map guess exceeds the finite range.");
                    if (!distinct.Add(location))
                        continue;
                    if (distinct.Count > maxCandidates)
                        throw new ArithmeticException("The map chain produced too many distinct inverse guesses.");
                    candidates.Add(location);
                }
                sites = candidates.ToArray();
            }
            return sites;
        }

        private protected override Point3d EvaluateOriented(Point3d parameters, int order, Span<Vector3d> partials)
        {
            var point = Maps[0].EvaluateDerivatives(parameters, order, partials);
            Span<Vector3d> outer = stackalloc Vector3d[MaximumPartials];
            Span<Vector3d> composed = stackalloc Vector3d[MaximumPartials];
            var result = composed[..partials.Length];
            foreach (var map in Maps.AsSpan(1))
            {
                point = map.EvaluateDerivatives(map.ReadProjectionPoint(point), order, outer);
                new VolumeDerivativeJet(order, outer, map.Frame).ComposeVolume(partials, result);
                CopyFinitePartials(result, partials);
            }
            return point;
        }
    }
}
