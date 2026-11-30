import 'dart:math' as math;
import 'dart:typed_data';

import 'package:just_recast/just_recast.dart';
import 'package:test/test.dart';

/// Triangles of boxes (outward faces) and a ramp, y up.
class Geometry {
  final List<double> v = [];
  final List<int> i = [];

  void _tri(List<double> a, List<double> b, List<double> c, List<double> outward) {
    // the face's normal must point outward: flip it when it does not
    final e0 = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
    final e1 = [c[0] - a[0], c[1] - a[1], c[2] - a[2]];
    final nx = e0[1] * e1[2] - e0[2] * e1[1];
    final ny = e0[2] * e1[0] - e0[0] * e1[2];
    final nz = e0[0] * e1[1] - e0[1] * e1[0];
    final flip = nx * outward[0] + ny * outward[1] + nz * outward[2] < 0;
    final base = v.length ~/ 3;
    v.addAll([...a, ...(flip ? c : b), ...(flip ? b : c)]);
    i.addAll([base, base + 1, base + 2]);
  }

  void quad(List<double> a, List<double> b, List<double> c, List<double> d, List<double> outward) {
    _tri(a, b, c, outward);
    _tri(a, c, d, outward);
  }

  void box(double x0, double y0, double z0, double x1, double y1, double z1) {
    List<double> p(double x, double y, double z) => [x, y, z];
    quad(p(x0, y1, z0), p(x1, y1, z0), p(x1, y1, z1), p(x0, y1, z1), [0, 1, 0]);
    quad(p(x0, y0, z0), p(x1, y0, z0), p(x1, y0, z1), p(x0, y0, z1), [0, -1, 0]);
    quad(p(x0, y0, z0), p(x1, y0, z0), p(x1, y1, z0), p(x0, y1, z0), [0, 0, -1]);
    quad(p(x0, y0, z1), p(x1, y0, z1), p(x1, y1, z1), p(x0, y1, z1), [0, 0, 1]);
    quad(p(x0, y0, z0), p(x0, y0, z1), p(x0, y1, z1), p(x0, y1, z0), [-1, 0, 0]);
    quad(p(x1, y0, z0), p(x1, y0, z1), p(x1, y1, z1), p(x1, y1, z0), [1, 0, 0]);
  }

  /// A slope from (x0, 0) up to (x1, h) along x, z0..z1 wide.
  void ramp(double x0, double x1, double z0, double z1, double h) {
    quad([x0, 0, z0], [x1, h, z0], [x1, h, z1], [x0, 0, z1], [0, 1, 0]);
  }

  NavMeshInput toInput() => NavMeshInput()..addTriangles(Float32List.fromList(v), Int32List.fromList(i));
}

/// A 40 x 40 m floor; a wall across it at z 0 with a 2 m gap at x 15..17; a
/// 3 m high platform at x 8..14, z -10..-4 with a ramp up to it from x 0.
Geometry level() => Geometry()
  ..box(-20, -0.5, -20, 20, 0, 20)
  ..box(-20, 0, -0.5, 15, 3, 0.5)
  ..box(17, 0, -0.5, 20, 3, 0.5)
  ..box(8, 0, -10, 14, 3, -4)
  ..ramp(0, 8, -9.5, -4.5, 3);

double length(Float32List p, int count) {
  var d = 0.0;
  for (var k = 1; k < count; k++) {
    final dx = p[k * 3] - p[k * 3 - 3], dy = p[k * 3 + 1] - p[k * 3 - 2], dz = p[k * 3 + 2] - p[k * 3 - 1];
    d += math.sqrt(dx * dx + dy * dy + dz * dz);
  }
  return d;
}

void main() {
  test('the library is in the build', () {
    expect(Recast.check(), isNull);
    expect(Recast.version, '1.6.0');
  });

  group('a baked level', () {
    late NavMeshBake bake;
    late NavWorld world;

    setUpAll(() {
      bake = level().toInput().bake(const NavMeshConfig());
      // ignore: avoid_print
      print('BAKE $bake');
      world = NavWorld.load(bake.data, maxAgents: 16);
    });
    tearDownAll(() => world.dispose());

    test('it has tiles and polygons', () {
      final s = world.stats;
      expect(s.tiles, greaterThan(0));
      expect(s.polygons, greaterThan(10));
      expect(bake.milliseconds, lessThan(2000));
    });

    test('a path goes round the wall, through its gap', () {
      final path = Float32List(NavWorld.maxPathPoints * 3);
      final count = world.findPath(-10, 0, 10, -10, 0, -15, path);
      expect(count, greaterThan(2));
      expect(world.lastPathPartial, isFalse);
      // it passes the wall's line (z 0) inside the gap
      var crossed = false;
      for (var k = 1; k < count; k++) {
        final za = path[k * 3 - 1], zb = path[k * 3 + 2];
        if ((za > 0) != (zb > 0)) {
          final t = za / (za - zb);
          final x = path[k * 3 - 3] + (path[k * 3] - path[k * 3 - 3]) * t;
          expect(x, inInclusiveRange(15, 17), reason: 'crosses at x $x');
          crossed = true;
        }
      }
      expect(crossed, isTrue);
      expect(length(path, count), greaterThan(50), reason: 'the long way round');
    });

    test('the platform is reached up the ramp', () {
      final path = Float32List(NavWorld.maxPathPoints * 3);
      final count = world.findPath(-5, 0, -7, 11, 3, -7, path);
      expect(count, greaterThan(1));
      expect(world.lastPathPartial, isFalse);
      expect(path[count * 3 - 2], closeTo(3, 0.3), reason: 'ends up on top');
    });

    test('a straight walk into the wall stops at it', () {
      final normal = Float32List(3);
      final t = world.raycast(-10, 0, 5, -10, 0, -5, normal: normal);
      expect(t, isNotNull);
      expect(t!, lessThan(0.5));
      expect(normal[2], greaterThan(0.9), reason: 'the wall faces the walker');
    });

    test('walls and triangles can be read', () {
      expect(world.wallEdges().length ~/ 6, greaterThan(10));
      final (tris, areas) = world.debugTriangles();
      expect(tris.length ~/ 9, greaterThan(10));
      expect(areas.every((a) => a == 1), isTrue);
    });

    test('an obstacle in the gap closes it until removed', () {
      final path = Float32List(NavWorld.maxPathPoints * 3);
      final box = world.addBoxObstacle(16, 0, 0, 1.4, 1.5, 1, 0);
      expect(box, isNonZero);
      var steps = 0;
      while (world.update(1 / 60, crowd: false) && steps < 200) {
        steps++;
      }
      world.findPath(-10, 0, 10, -10, 0, -15, path);
      expect(world.lastPathPartial, isTrue, reason: 'the gap is shut');
      expect(world.removeObstacle(box), isTrue);
      while (world.update(1 / 60, crowd: false) && steps < 400) {
        steps++;
      }
      world.findPath(-10, 0, 10, -10, 0, -15, path);
      expect(world.lastPathPartial, isFalse, reason: 'open again');
    });

    test('crowd agents walk to their target and keep apart', () {
      final a = world.addAgent(-12, 0, 10);
      final b = world.addAgent(-12, 0, 12);
      expect(a, greaterThanOrEqualTo(0));
      expect(world.setAgentTarget(a, 10, 0, 10), isTrue);
      expect(world.setAgentTarget(b, 10, 0, 10), isTrue);
      final sw = Stopwatch()..start();
      for (var k = 0; k < 60 * 12; k++) {
        world.update(1 / 60);
      }
      sw.stop();
      final s = world.readAgents();
      double at(int agent, int i) => s[agent * NavAgentSlot.stride + NavAgentSlot.position + i];
      final ax = at(a, 0), az = at(a, 2), bx = at(b, 0), bz = at(b, 2);
      expect(math.sqrt((ax - 10) * (ax - 10) + (az - 10) * (az - 10)), lessThan(1.5));
      expect(math.sqrt((ax - bx) * (ax - bx) + (az - bz) * (az - bz)), greaterThan(0.5), reason: 'not on top of each other');
      // ignore: avoid_print
      print('CROWD 2 agents x 720 steps: ${(sw.elapsedMicroseconds / 720).toStringAsFixed(1)} us a step');
      world.removeAgent(a);
      world.removeAgent(b);
    });

    test('paths are fast', () {
      final path = Float32List(NavWorld.maxPathPoints * 3);
      final r = math.Random(3);
      const n = 2000;
      final sw = Stopwatch()..start();
      for (var k = 0; k < n; k++) {
        world.findPath(r.nextDouble() * 36 - 18, 0, r.nextDouble() * 36 - 18, r.nextDouble() * 36 - 18, 0, r.nextDouble() * 36 - 18, path);
      }
      sw.stop();
      final us = sw.elapsedMicroseconds / n;
      // ignore: avoid_print
      print('PATH ${us.toStringAsFixed(1)} us a query');
      expect(us, lessThan(200));
    });

    test('a bake survives saving and loading', () {
      final again = NavWorld.load(Uint8List.fromList(bake.data));
      expect(again.stats.polygons, world.stats.polygons);
      again.dispose();
    });
  });

  test('a link joins two floors that nothing else does', () {
    final g = Geometry()
      ..box(0, -0.5, 0, 10, 0, 10)
      ..box(14, -0.5, 0, 24, 0, 10);
    final noLink = NavWorld.load(g.toInput().bake(const NavMeshConfig()).data);
    final input = g.toInput()
      ..addLink(Float32List.fromList([9.5, 0, 5]), Float32List.fromList([14.5, 0, 5]), radius: 0.5);
    final linked = NavWorld.load(input.bake(const NavMeshConfig()).data);
    final path = Float32List(NavWorld.maxPathPoints * 3);
    final flags = Uint8List(NavWorld.maxPathPoints);
    noLink.findPath(2, 0, 5, 20, 0, 5, path);
    expect(noLink.lastPathPartial, isTrue);
    final count = linked.findPath(2, 0, 5, 20, 0, 5, path, flags: flags);
    expect(linked.lastPathPartial, isFalse);
    expect(flags.take(count).any((f) => f & 4 != 0), isTrue, reason: 'the path uses the link');
    noLink.dispose();
    linked.dispose();
  });

  test('a volume of area 0 cuts the navmesh, a costly area is walked round', () {
    final g = Geometry()..box(-10, -0.5, -10, 10, 0, 10);
    final square = Float32List.fromList([-2, 0, -10, 2, 0, -10, 2, 0, 6, -2, 0, 6]);
    final cut = NavWorld.load((g.toInput()..addVolume(square, -1, 1, 0)).bake(const NavMeshConfig()).data);
    final normal = Float32List(3);
    expect(cut.raycast(-6, 0, 0, 6, 0, 0, normal: normal), isNotNull, reason: 'the strip is cut out');
    final costly = NavWorld.load((g.toInput()..addVolume(square, -1, 1, 5)).bake(const NavMeshConfig()).data);
    costly.setAreaCost(5, 50);
    final path = Float32List(NavWorld.maxPathPoints * 3);
    final count = costly.findPath(-6, 0, 0, 6, 0, 0, path);
    expect(length(path, count), greaterThan(12.5), reason: 'goes round the dear strip');
    cut.dispose();
    costly.dispose();
  });

  test('worlds are freed', () {
    expect(Recast.liveWorlds, 0);
  });
}
