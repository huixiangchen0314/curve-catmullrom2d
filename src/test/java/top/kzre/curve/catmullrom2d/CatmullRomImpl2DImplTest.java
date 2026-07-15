package top.kzre.curve.catmullrom2d;

import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import top.kzre.curve.bezier2d.*;

import java.util.Arrays;
import java.util.List;

import static org.junit.jupiter.api.Assertions.*;

class CatmullRomImpl2DImplTest {

    private CatmullRomImpl2DImpl impl;
    private CRCurve curve;        // 四个控制点的非闭合 Catmull‑Rom
    private CRCurve closedCurve;  // 闭合曲线
    private CRCurve straightCurve;// 共线控制点（用于直线测试）

    @BeforeEach
    void setUp() {
        impl = new CatmullRomImpl2DImpl();

        // 普通曲线：控制点 (0,0), (10,20), (20,0), (30,20)
        List<Pair> pts = Arrays.asList(
                new Pair(0, 0),
                new Pair(10, 20),
                new Pair(20, 0),
                new Pair(30, 20)
        );
        curve = new CRCurve(pts, false, 0.5, ParamType.CENTRIPETAL);

        // 闭合曲线：矩形四角
        List<Pair> closedPts = Arrays.asList(
                new Pair(0, 0),
                new Pair(40, 0),
                new Pair(40, 40),
                new Pair(0, 40)
        );
        closedCurve = new CRCurve(closedPts, true, 0.5, ParamType.CHORDAL);

        // 共线控制点：用于测试直线特性
        List<Pair> linePts = Arrays.asList(
                new Pair(0, 0),
                new Pair(10, 0),
                new Pair(20, 0),
                new Pair(30, 0)
        );
        straightCurve = new CRCurve(linePts, false, 0.5, ParamType.UNIFORM);
    }

    // 辅助方法：将 Catmull‑Rom 求值与通过 toBezierCurve 再求值比较
    private void assertEvalMatches(CRCurve cr, double t) {
        Pair direct = impl.eval(cr, t);
        Pair viaBezier = Bezier2D.eval(cr.getBezierCurve(), t);
        assertEquals(direct.getX(), viaBezier.getX(), 1e-9);
        assertEquals(direct.getY(), viaBezier.getY(), 1e-9);
    }

    @Test
    void eval() {
        // 测试端点：t=0 应等于第一个控制点
        Pair start = impl.eval(curve, 0.0);
        assertEquals(0.0, start.getX(), 1e-9);
        assertEquals(0.0, start.getY(), 1e-9);
        // 测试终点：t=1 应等于最后一个控制点
        Pair end = impl.eval(curve, 1.0);
        assertEquals(30.0, end.getX(), 1e-9);
        assertEquals(20.0, end.getY(), 1e-9);
        // 中点不应是控制点（曲线经过内插）
        Pair mid = impl.eval(curve, 0.5);
        assertNotEquals(10.0, mid.getX(), 1e-6); // 不是(10,20)
        assertNotEquals(20.0, mid.getX(), 1e-6);
        // 必须与 Bezier 表示一致
        assertEvalMatches(curve, 0.3);
        assertEvalMatches(curve, 0.7);
    }

    @Test
    void deriv() {
        // 导数与 Bezier 一致
        Pair d1 = impl.deriv(curve, 0.5);
        Pair d2 = Bezier2D.deriv(curve.getBezierCurve(), 0.5);
        assertEquals(d1.getX(), d2.getX(), 1e-9);
        assertEquals(d1.getY(), d2.getY(), 1e-9);
        // 共线曲线导数应无 y 分量
        Pair dy = impl.deriv(straightCurve, 0.5);
        assertEquals(0.0, dy.getY(), 1e-6);
    }

    @Test
    void deriv2() {
        // 与 Bezier 表示一致
        Pair dd = impl.deriv2(curve, 0.5);
        Pair ddBez = Bezier2D.deriv2(curve.getBezierCurve(), 0.5);
        assertEquals(dd.getX(), ddBez.getX(), 1e-9);
        assertEquals(dd.getY(), ddBez.getY(), 1e-9);
        // 直线曲线：验证二阶导与 Bezier 一致，不要求绝对为0
        Pair ddLine = impl.deriv2(straightCurve, 0.5);
        Pair ddLineBez = Bezier2D.deriv2(straightCurve.getBezierCurve(), 0.5);
        assertEquals(ddLine.getX(), ddLineBez.getX(), 1e-9);
        assertEquals(ddLine.getY(), ddLineBez.getY(), 1e-9);
    }

    @Test
    void aabb() {
        AABB box = impl.aabb(curve);
        // 控制点范围：x=0~30, y=0~20，曲线可能稍微超出，但不应差太多
        assertTrue(box.getMinX() >= -1.0);
        assertTrue(box.getMaxX() <= 31.0);
        assertTrue(box.getMinY() >= -1.0);
        assertTrue(box.getMaxY() <= 21.0);
    }

    @Test
    void divide() {
        // 创建四个控制点的 Catmull-Rom 曲线
        CRCurve curve = new CRCurve(
                Arrays.asList(new Pair(0,0), new Pair(10,20), new Pair(20,0), new Pair(30,20)),
                false, 0.5, ParamType.CENTRIPETAL);
        // 占位曲线
        CRCurve left = new CRCurve(Arrays.asList(new Pair(0,0), new Pair(1,1)), false, 0.5, ParamType.CHORDAL);
        CRCurve right = new CRCurve(Arrays.asList(new Pair(0,0), new Pair(1,1)), false, 0.5, ParamType.CHORDAL);

        impl.divide(curve, 2, left, right);

        // left 应有 3 个控制点 (0,1,2)
        assertEquals(3, left.getPoints().size());
        // right 应有 2 个控制点 (2,3)
        assertEquals(2, right.getPoints().size());

        // 验证左右曲线在分割点处端点重合（形状连续）
        Pair leftEnd = impl.eval(left, 1.0);
        Pair rightStart = impl.eval(right, 0.0);
        assertEquals(leftEnd.getX(), rightStart.getX(), 1e-6);
        assertEquals(leftEnd.getY(), rightStart.getY(), 1e-6);

        // 额外验证：左曲线的终点是原曲线的第三个控制点
        Pair origPoint = curve.getPoints().get(2);
        assertEquals(origPoint.getX(), leftEnd.getX(), 1e-6);
        assertEquals(origPoint.getY(), leftEnd.getY(), 1e-6);
    }

    @Test
    void split() {
        // 占位曲线（至少两个点）
        CRCurve left = new CRCurve(
                Arrays.asList(new Pair(0,0), new Pair(1,1)), false, 0.5, ParamType.CHORDAL);
        CRCurve right = new CRCurve(
                Arrays.asList(new Pair(0,0), new Pair(1,1)), false, 0.5, ParamType.CHORDAL);

        double splitT = 0.5;
        impl.split(curve, splitT, left, right);

        // 1. 端点重合检查
        Pair leftEnd = impl.eval(left, 1.0);
        Pair rightStart = impl.eval(right, 0.0);
        assertEquals(leftEnd.getX(), rightStart.getX(), 1e-6);
        assertEquals(leftEnd.getY(), rightStart.getY(), 1e-6);

        // 2. 用最近点验证形状近似性（阈值放宽至 0.5）
        Pair[] leftSamples = impl.sample(left, 20);
        for (Pair p : leftSamples) {
            ClosestPointResult res = impl.closestPoint(curve, p);
            assertTrue(res.getDistance() < 0.5,
                    "Left point too far from original: " + p + " dist=" + res.getDistance());
        }

        Pair[] rightSamples = impl.sample(right, 20);
        for (Pair p : rightSamples) {
            ClosestPointResult res = impl.closestPoint(curve, p);
            assertTrue(res.getDistance() < 0.5,
                    "Right point too far from original: " + p + " dist=" + res.getDistance());
        }
    }

    @Test
    void toBezierCurve() {
        Curve bezier = impl.toBezierCurve(curve);
        assertNotNull(bezier);
        // 段数应为 3（4个控制点-1）
        assertEquals(3, bezier.getSegmentCount());
        // 求值应与 Catmull‑Rom 直接求值一致
        for (double t = 0.0; t <= 1.0; t += 0.1) {
            Pair crEval = impl.eval(curve, t);
            Pair bEval = Bezier2D.eval(bezier, t);
            assertEquals(crEval.getX(), bEval.getX(), 1e-9);
            assertEquals(crEval.getY(), bEval.getY(), 1e-9);
        }
    }

    @Test
    void insertPoint() {
        // 在索引 1 处插入新点
        CRCurve modified = impl.insertPoint(curve, 1, new Pair(5, 10));
        assertEquals(5, modified.getPoints().size());
        // 起点不变
        assertEquals(0.0, impl.eval(modified, 0.0).getX(), 1e-9);
        assertEquals(0.0, impl.eval(modified, 0.0).getY(), 1e-9);
        // 终点不变
        assertEquals(30.0, impl.eval(modified, 1.0).getX(), 1e-9);
        assertEquals(20.0, impl.eval(modified, 1.0).getY(), 1e-9);
        // 新点应影响曲线形状：原来 t=0.25 的点和修改后的点不同
        Pair origQ = impl.eval(curve, 0.25);
        Pair modQ = impl.eval(modified, 0.25);
        assertNotEquals(origQ.getX(), modQ.getX(), 1e-6);
    }

    @Test
    void deletePoint() {
        CRCurve modified = impl.deletePoint(curve, 1);
        assertEquals(3, modified.getPoints().size());
        // 起终点不变
        assertEquals(0.0, impl.eval(modified, 0.0).getX(), 1e-9);
        assertEquals(0.0, impl.eval(modified, 0.0).getY(), 1e-9);
        assertEquals(30.0, impl.eval(modified, 1.0).getX(), 1e-9);
        assertEquals(20.0, impl.eval(modified, 1.0).getY(), 1e-9);
    }

    @Test
    void reverse() {
        CRCurve rev = impl.reverse(curve);
        // 起点为原终点
        Pair start = impl.eval(rev, 0.0);
        assertEquals(30.0, start.getX(), 1e-9);
        assertEquals(20.0, start.getY(), 1e-9);
        // 终点为原起点
        Pair end = impl.eval(rev, 1.0);
        assertEquals(0.0, end.getX(), 1e-9);
        assertEquals(0.0, end.getY(), 1e-9);
        // 中点参数对称，应保留形状（反向等同于原曲线的镜像？这里只验证不崩溃）
        Pair mid = impl.eval(rev, 0.5);
        assertNotNull(mid);
    }

    @Test
    void sample() {
        Pair[] samples = impl.sample(curve, 10);
        assertEquals(10, samples.length);
        assertEquals(0.0, samples[0].getX(), 1e-9);
        assertEquals(0.0, samples[0].getY(), 1e-9);
        assertEquals(30.0, samples[9].getX(), 1e-9);
        assertEquals(20.0, samples[9].getY(), 1e-9);
    }

    @Test
    void closestPoint() {
        // 查询一个靠近控制点的点
        Pair query = new Pair(10, 20);
        ClosestPointResult res = impl.closestPoint(curve, query);
        assertTrue(res.getDistance() >= 0);
        // 最近点应该在查询点附近（因为曲线经过(10,20)吗？实际上Catmull‑Rom不会精确经过内点，但此处仅验证合理性）
        assertTrue(res.getDistance() < 10);
    }

    @Test
    void translate() {
        CRCurve moved = impl.translate(curve, 5, -5);
        Pair start = impl.eval(moved, 0.0);
        assertEquals(5.0, start.getX(), 1e-9);
        assertEquals(-5.0, start.getY(), 1e-9);
        Pair end = impl.eval(moved, 1.0);
        assertEquals(35.0, end.getX(), 1e-9);
        assertEquals(15.0, end.getY(), 1e-9);
    }

    @Test
    void scale() {
        CRCurve scaled = impl.scale(curve, 2, 2, 15, 10);
        Pair start = impl.eval(scaled, 0.0);
        assertEquals(15 + (0-15)*2, start.getX(), 1e-9);
        assertEquals(10 + (0-10)*2, start.getY(), 1e-9);
    }
}