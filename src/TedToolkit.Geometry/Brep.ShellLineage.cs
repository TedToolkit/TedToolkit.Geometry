// Tracks the shell copy roles described in SolidCore's solidcore-ops/src/history.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private sealed partial class ShellLineage(bool outerOffset, SupportOffsetLineage? outerOrigins = null,
        SupportOffsetLineage? innerOrigins = null, (BrepFaceId Face, BrepEdgeId Edge)? innerFaceAlongEdge = null)
    {
        private readonly SupportOffsetLineage _outer = outerOrigins ?? new();
        private readonly SupportOffsetLineage _inner = innerOrigins ?? new();
        private PlanarBooleanImprint? _left;
        private PlanarBooleanImprint? _right;
        private AxialSliceSources? _slices;

        public (bool Offset, int Source)[][]? Faces { get; private set; }
        public int[][]? Edges { get; private set; }
        public int?[]? FaceSourcesAlongEdges { get; private set; }
        public bool TrackTransverseImprints { get; private set; }

        public void ReadClosedBoundary(int faceCount, int edgeCount)
        {
            // Closed analytic walls compose the exterior first, with corresponding edge order on each copy.
            Faces = new (bool, int)[2 * faceCount][];
            for (var i = 0; i < Faces.Length; i++)
                Faces[i] = [(i < faceCount ? outerOffset : !outerOffset, i % faceCount)];
            Edges = new int[2 * edgeCount][];
            for (var i = 0; i < Edges.Length; i++)
                Edges[i] = [i % edgeCount];
        }

        public void ReadTangentSphericalOpening(TangentSphericalOpening source)
        {
            Faces = [[(false, source.Dome.Index)], [(false, source.Wall.Index)], [(false, source.Bottom.Index)],
                [(true, source.Wall.Index)], [(true, source.Bottom.Index)]];
            Edges = [[source.OpeningRim.Index], [source.OpeningRim.Index], [source.DomeMeridian.Index], [source.BaseRim.Index],
                [source.WallMeridian.Index], [source.BaseRim.Index], [source.WallMeridian.Index]];
        }

        public void ReadSplitSphericalOpening(Brep stock, Brep shell, ShellLineage stockHistory,
            (BrepFaceId Wall, BrepFaceId Bottom) sourceFaces, (BrepEdgeId Equator, BrepEdgeId Bottom, BrepEdgeId WallSeam) sourceEdges)
        {
            // The temporary cylinder's top cap supplies the bridge's geometry. On the real
            // operand there is only the equatorial edge at that station.
            const int flank = 0, bottom = 1, top = 2;
            (bool Offset, int Source)[] expected = [(false, flank), (false, bottom), (true, flank), (true, bottom), (false, top)];
            if (stockHistory.Faces is not { } faces || stockHistory.Edges is not { } edges ||
                faces.Length != expected.Length || faces.Length != shell._faces.Length || edges.Length != shell._edges.Length ||
                faces.Any(origins => origins is not { Length: 1 }) || !faces.Select(origins => origins[0]).ToHashSet().SetEquals(expected))
                throw MissingCorrespondence();

            var stockLower = stock.GetFaceEdgeIds(new(bottom)).Single();
            var stockUpper = stock.GetFaceEdgeIds(new(top)).Single();
            var stockSeam = stock.GetFaceEdgeIds(new(flank)).Single(edge => edge != stockLower && edge != stockUpper);
            var edgeMap = new Dictionary<int, int>
            {
                [stockLower.Index] = sourceEdges.Bottom.Index,
                [stockUpper.Index] = sourceEdges.Equator.Index,
                [stockSeam.Index] = sourceEdges.WallSeam.Index,
            };
            if (edges.Any(origins => origins is not { Length: 1 } || !edgeMap.ContainsKey(origins[0])) ||
                edgeMap.Keys.Any(edge => edges.Count(origins => origins[0] == edge) != 2))
                throw MissingCorrespondence();

            var bridge = new BrepFaceId(Array.FindIndex(faces, origins => origins[0].Source == top));
            var rails = shell.GetFaceEdgeIds(bridge);
            if (shell.GetFace(bridge).Loops.Length != 2 || rails.Length != 2 ||
                rails.Any(rail => edges[rail.Index][0] != stockUpper.Index))
                throw MissingCorrespondence();

            Faces = new (bool Offset, int Source)[faces.Length][];
            for (var i = 0; i < faces.Length; i++)
            {
                var (offset, original) = faces[i][0];
                Faces[i] = original == top ? [] : [(offset, original == flank ? sourceFaces.Wall.Index : sourceFaces.Bottom.Index)];
            }
            Edges = Array.ConvertAll(edges, origins => new[] { edgeMap[origins[0]] });
            FaceSourcesAlongEdges = new int?[faces.Length];
            FaceSourcesAlongEdges[bridge.Index] = sourceEdges.Equator.Index;

            static NotSupportedException MissingCorrespondence() =>
                new("The bridged spherical opening has no exact cylindrical wall correspondence.");
        }

        public void ReadRoundedBottomCapsule(Brep result, BrepFaceId[] faces, BrepEdgeId[] rims, BrepEdgeId[] seams,
            (BrepFaceId Round, BrepFaceId Wall, BrepFaceId Dome) sourceFaces,
            (BrepEdgeId Bottom, BrepEdgeId Shoulder, BrepEdgeId Equator) sourceRims,
            (BrepEdgeId Round, BrepEdgeId Wall, BrepEdgeId Dome) sourceSeams)
        {
            const int bandCount = 6;
            if (faces.Length != bandCount || rims.Length != bandCount || seams.Length != bandCount ||
                result._faces.Length != bandCount || result._edges.Length != 2 * bandCount)
                throw MissingCorrespondence();

            (bool Offset, int Source)[][] faceOrigins =
            [
                [(false, sourceFaces.Round.Index)], [(false, sourceFaces.Wall.Index)], [(false, sourceFaces.Dome.Index)],
                [(true, sourceFaces.Wall.Index)], [(true, sourceFaces.Round.Index)], [],
            ];
            // The mated upper inset rim continues the equator. Neither that rim nor the
            // clipped dome seam asserts correspondence with the old pole vertex.
            BrepEdgeId[] rimOrigins = [sourceRims.Bottom, sourceRims.Shoulder, sourceRims.Equator,
                sourceRims.Equator, sourceRims.Shoulder, sourceRims.Bottom];
            BrepEdgeId?[] seamOrigins = [sourceSeams.Round, sourceSeams.Wall, sourceSeams.Dome, sourceSeams.Wall, sourceSeams.Round, null];
            Faces = new (bool Offset, int Source)[result._faces.Length][];
            Edges = new int[result._edges.Length][];
            for (var i = 0; i < bandCount; i++)
            {
                var previous = faces[(i + bandCount - 1) % bandCount];
                var ringUses = result.GetRadialEdgeUses(rims[i]);
                var seamUses = result.GetRadialEdgeUses(seams[i]);
                var joinsBands = ringUses.Length == 2 &&
                    (ringUses[0].Face == previous && ringUses[1].Face == faces[i] ||
                     ringUses[0].Face == faces[i] && ringUses[1].Face == previous);
                if (!joinsBands || seamUses.Length != 2 || seamUses[0].Face != faces[i] || seamUses[1].Face != faces[i])
                    throw MissingCorrespondence();
                Faces[faces[i].Index] = faceOrigins[i];
                Edges[rims[i].Index] = [rimOrigins[i].Index];
                Edges[seams[i].Index] = seamOrigins[i] is { } original ? [original.Index] : [];
            }

            FaceSourcesAlongEdges = new int?[result._faces.Length];
            FaceSourcesAlongEdges[faces[^1].Index] = sourceRims.Bottom.Index;

            static NotSupportedException MissingCorrespondence() =>
                new("The rounded capsule shell has no exact rim and seam correspondence.");
        }

        public void ReadClosedMappedOffset(Brep source, SupportOffsetLineage offset)
        {
            // Compose places the exterior first. Reversing the cavity face uses leaves the stored IDs intact.
            var sourceFaces = Enumerable.Range(0, source._faces.Length).Select(i => new[] { (Offset: false, Source: i) });
            var sourceEdges = Enumerable.Range(0, source._edges.Length).Select(i => new[] { i });
            var offsetFaces = offset.Faces!.Select(origins => origins.Select(i => (Offset: true, Source: i)).ToArray());
            var offsetEdges = offset.Edges!;
            Faces = outerOffset ? [..offsetFaces, ..sourceFaces] : [..sourceFaces, ..offsetFaces];
            Edges = outerOffset ? [..offsetEdges, ..sourceEdges] : [..sourceEdges, ..offsetEdges];
        }

        public void ReadFootprintCavities(Brep source, (Brep Cell, SupportOffsetLineage? Origins)[] cavities)
        {
            Faces = [..Enumerable.Range(0, source._faces.Length).Select(i => new[] { (false, i) }),
                ..cavities.SelectMany(cavity => cavity.Origins!.Faces!)
                    .Select(origins => origins.Select(i => (true, i)).ToArray())];
            Edges = [..Enumerable.Range(0, source._edges.Length).Select(i => new[] { i }),
                ..cavities.SelectMany(cavity => cavity.Origins!.Edges!)];
        }

        public void ReadRebuiltOpenings(Brep source, Brep cavity, SupportOffsetLineage inner, bool[] retained,
            List<int> openingSources, Dictionary<BrepEdgeId, BrepEdgeId> edgeMap, int edgeCount)
        {
            var faceCount = source._faces.Length;
            Faces = [.. Enumerable.Range(0, faceCount).Where(i => retained[i]).Select(i => new[] { (false, i) }),
                .. Enumerable.Range(0, cavity._faces.Length).Where(i => retained[faceCount + i])
                    .Select(i => inner.Faces![i].Select(origin => (true, origin)).ToArray()),
                .. openingSources.Select(i => new[] { (false, i) })];
            Edges = new int[edgeCount][];
            var edgeOffset = source._edges.Length;
            foreach (var (before, after) in edgeMap)
                Edges[after.Index] = before.Index < edgeOffset ? [before.Index] : inner.Edges![before.Index - edgeOffset];
        }

        public void ReadOpenBranchCells(Brep source, SupportOffsetLineage inner, bool trackTransverseImprints = false)
        {
            _outer.Set(Enumerable.Range(0, source._faces.Length).Select(i => new[] { i }).ToArray(),
                Enumerable.Range(0, source._edges.Length).Select(i => new[] { i }).ToArray());
            _inner.Set(inner.Faces!, inner.Edges!);
            TrackTransverseImprints = trackTransverseImprints;
        }

        public void ReadSphericalCap(SphericalCapShell source, bool diskOpen, bool domeOpen)
        {
            var dome = source.Dome.Index;
            var disk = source.Disk.Index;
            int[] rim = [source.Rim.Index], seam = [source.Seam.Index];
            // The spherical constructors add the bands before their disks, in lower-to-upper order.
            if (diskOpen)
            {
                Faces = [[(outerOffset, dome)], [(!outerOffset, dome)], [(outerOffset, disk)]];
                Edges = [rim, seam, rim, seam];
            }
            else if (domeOpen)
            {
                Faces = [[(outerOffset, dome)], [(outerOffset, disk)], [(!outerOffset, disk)]];
                Edges = [rim, rim, seam];
            }
            else
            {
                Faces = [[(outerOffset, dome)], [(outerOffset, disk)], [(!outerOffset, dome)], [(!outerOffset, disk)]];
                Edges = [rim, seam, rim, seam];
            }
        }

        public void ReadCells(Brep source, int[] groups, Brep outer, List<int> outerSupports, Brep inner, List<int> innerSupports)
        {
            _outer.ReadPlanar(source, outer, groups, outerSupports);
            _inner.ReadPlanar(source, inner, groups, innerSupports);
        }

        public void ReadImprints(PlanarBooleanImprint left, PlanarBooleanImprint right) => (_left, _right) = (left, right);

        public void ReadTransverseImprints(ProtoFaceSectionImprint left, ProtoFaceSectionImprint right) =>
            ReadImprints(ReadTrackedPlanarImprint(left, _outer.Edges!.Length), ReadTrackedPlanarImprint(right, _inner.Edges!.Length));

        public void ReadBoundary(ShellLineage assembled) =>
            (Faces, Edges, FaceSourcesAlongEdges) = (assembled.Faces, assembled.Edges, assembled.FaceSourcesAlongEdges);

        public void ReadBoundary(ReadOnlySpan<BrepFaceUse> first, ReadOnlySpan<BrepFaceUse> second,
            Dictionary<(bool Other, BrepEdgeId Edge), BrepEdgeId> edgeIds, List<BooleanEdgeMate> mates, int edgeCount)
        {
            var faces = new (bool Offset, int Source)[first.Length + second.Length][];
            var alongEdges = innerFaceAlongEdge is null ? null : new int?[faces.Length];
            for (var i = 0; i < first.Length; i++)
                faces[i] = ReadFace(first[i], other: false, i);
            for (var i = 0; i < second.Length; i++)
                faces[first.Length + i] = ReadFace(second[i], other: true, first.Length + i);
            Faces = faces;
            if (alongEdges is not null)
                FaceSourcesAlongEdges = alongEdges;

            var edges = new List<int>?[edgeCount];
            foreach (var ((other, source), result) in edgeIds)
                AddEdge(source, other, result);
            foreach (var mate in mates)
                if (edgeIds.TryGetValue((false, mate.First), out var result))
                    AddEdge(mate.Second, other: true, result);
            Edges = Array.ConvertAll(edges, origins => origins is null ? [] : origins.Distinct().Order().ToArray());

            (bool, int)[] ReadFace(BrepFaceUse side, bool other, int result)
            {
                if (_slices is { } slices)
                {
                    var cap = other ? slices.UpperCut : slices.LowerCut;
                    return side.Face == cap.Face ? CopyFace(cap.OtherFace, inner: true) : CopyFace(side.Face, inner: false);
                }
                var imprint = other ? _right : _left;
                var index = imprint?.Fragments[side.Face.Index].Source.Index ?? side.Face.Index;
                if (other && innerFaceAlongEdge is { } bridge && bridge.Face.Index == index)
                {
                    alongEdges![result] = bridge.Edge.Index;
                    return [];
                }
                return CopyFace(new(index), other);
            }

            void AddEdge(BrepEdgeId edge, bool other, BrepEdgeId result)
            {
                if (_slices is { } slices)
                {
                    var cap = other ? slices.UpperCut : slices.LowerCut;
                    (edges[result.Index] ??= []).AddRange(edge == cap.Rim ? _inner.Edges![cap.OtherRim.Index] : _outer.Edges![edge.Index]);
                    return;
                }
                var index = (other ? _right : _left)?.EdgeSources![edge.Index] ?? edge.Index;
                if (index >= 0)
                    (edges[result.Index] ??= []).AddRange((other ? _inner : _outer).Edges![index]);
            }
        }

        private (bool, int)[] CopyFace(BrepFaceId face, bool inner) =>
            [..(inner ? _inner : _outer).Faces![face.Index].Select(source => (outerOffset != inner, source))];

        public void Compact(List<int>[] faceGroups, Dictionary<BrepEdgeId, BrepEdgeId> edgeMap, int edgeCount)
        {
            var faces = Faces!;
            Faces = [..faceGroups.Where(group => group.Count > 0)
                .Select(group => group.SelectMany(index => faces[index]).Distinct().ToArray())];
            var origins = Edges!;
            var edges = new List<int>?[edgeCount];
            foreach (var (previous, mapped) in edgeMap)
                (edges[mapped.Index] ??= []).AddRange(origins[previous.Index]);
            Edges = Array.ConvertAll(edges, sources => sources is null ? [] : sources.Distinct().Order().ToArray());
        }
    }
}
