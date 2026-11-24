package frc.robot.simulation;

import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Translation3d;
import frc.robot.Constants.FieldConstants;
import frc.robot.Constants.ShotModelConstants;
import frc.robot.utility.shooting.FuelShotConfig;
import java.util.ArrayList;
import java.util.List;

/** SI-unit rigid spheres. Field coordinates are blue-origin, x/y horizontal and z up. */
public final class FuelPhysics {
    public static final double RADIUS = ShotModelConstants.BALL_DIAMETER_METERS / 2.0;
    public static final double MASS = ShotModelConstants.BALL_MASS_KG;
    // Hollow foam ball approximation, also used to debit launch energy from the flywheel.
    public static final double INERTIA = (2.0 / 3.0) * MASS * RADIUS * RADIUS;
    public static final double GRAVITY = 9.80665;
    public static final double MAX_STEP_SECONDS = 0.005;
    public static final int MAX_BALLS = 256;
    public static final double LIFETIME_SECONDS = 45.0;
    private static final double AERO = 0.5 * 1.225 * Math.PI * RADIUS * RADIUS / MASS;
    // Contact coefficients are tuning assumptions, not measured REBUILT material properties.
    private static final double RESTITUTION = 0.55;
    private static final double SLIDING_FRICTION = 0.35;
    private static final double ROLLING_RESISTANCE = 0.035;
    private static final double HUB_HALF = 47.0 * 0.0254 / 2.0;
    private static final double OPENING_HALF = ShotModelConstants.HUB_OPENING_SPAN_METERS / 2.0;

    public static final class Ball {
        // Position, linear velocity, angular velocity. Angular velocity is a field-frame vector.
        private final double[] state = new double[9];
        private Rotation3d rotation = Rotation3d.kZero;
        private double age;

        private Ball(Translation3d position, Translation3d velocity, Translation3d spin) {
            setVector(state, 0, position);
            setVector(state, 3, velocity);
            setVector(state, 6, spin);
        }

        public Translation3d position() { return vector(state, 0); }
        public Translation3d velocity() { return vector(state, 3); }
        public Translation3d spin() { return vector(state, 6); }
        public Pose3d pose() { return new Pose3d(position(), rotation); }
        public double energy() {
            return 0.5 * MASS * dot(velocity(), velocity())
                + 0.5 * INERTIA * dot(spin(), spin()) + MASS * GRAVITY * state[2];
        }
    }

    private final List<Ball> balls = new ArrayList<>();
    private final double[] a = new double[9], b = new double[9], c = new double[9],
        d = new double[9], temp = new double[9];
    private Translation3d wind = Translation3d.kZero;
    private long launched, scored;

    public List<Ball> balls() { return List.copyOf(balls); }
    public long launched() { return launched; }
    public long scored() { return scored; }
    public void setWind(Translation3d metersPerSecond) {
        requireFinite(metersPerSecond);
        wind = metersPerSecond;
    }

    public Ball launch(Translation3d position, Translation3d velocity, Translation3d spin) {
        requireFinite(position);
        requireFinite(velocity);
        requireFinite(spin);
        if (balls.size() == MAX_BALLS) balls.remove(0);
        Ball ball = new Ball(position, velocity, spin);
        balls.add(ball);
        launched++;
        return ball;
    }

    public Pose3d[] poses() { return balls.stream().map(Ball::pose).toArray(Pose3d[]::new); }

    public void step(double seconds) {
        if (!Double.isFinite(seconds) || seconds < 0 || seconds > 0.1)
            throw new IllegalArgumentException("Fuel frame duration must be in [0, 0.1] seconds");
        int steps = (int) Math.ceil(seconds / MAX_STEP_SECONDS);
        for (int i = 0; i < steps; i++) substep(seconds / steps);
    }

    private void substep(double dt) {
        for (var iterator = balls.iterator(); iterator.hasNext();) {
            Ball ball = iterator.next();
            Translation3d previous = ball.position();
            integrate(ball, dt);
            ball.age += dt;
            if (score(ball, previous)) {
                scored++;
                iterator.remove();
                continue;
            }
            if (ball.age >= LIFETIME_SECONDS) {
                iterator.remove();
                continue;
            }
            ground(ball, dt);
            walls(ball);
            hub(ball, FieldConstants.BLUE_HUB_CENTER.getX(), FieldConstants.BLUE_HUB_CENTER.getY());
            hub(ball, FieldConstants.RED_HUB_CENTER.getX(), FieldConstants.RED_HUB_CENTER.getY());
        }
        for (int i = 0; i < balls.size(); i++) {
            for (int j = i + 1; j < balls.size(); j++) collide(balls.get(i), balls.get(j));
        }
    }

    /** RK4 integrates gravity, drag relative to moving air, Magnus lift, and spin drag. */
    private void integrate(Ball ball, double dt) {
        double[] s = ball.state;
        derivative(s, a);
        for (int i = 0; i < 9; i++) temp[i] = s[i] + a[i] * dt / 2;
        derivative(temp, b);
        for (int i = 0; i < 9; i++) temp[i] = s[i] + b[i] * dt / 2;
        derivative(temp, c);
        for (int i = 0; i < 9; i++) temp[i] = s[i] + c[i] * dt;
        derivative(temp, d);
        for (int i = 0; i < 9; i++) s[i] += dt * (a[i] + 2*b[i] + 2*c[i] + d[i]) / 6;
        double spin = ball.spin().getNorm();
        if (spin > 1e-9) ball.rotation = ball.rotation.rotateBy(
            new Rotation3d(VecBuilder.fill(s[6], s[7], s[8]), spin * dt));
    }

    private void derivative(double[] s, double[] out) {
        Translation3d relative = vector(s, 3).minus(wind);
        double speed = relative.getNorm();
        Translation3d spinCrossVelocity = cross(vector(s, 6), relative);
        double crossMagnitude = spinCrossVelocity.getNorm();
        // Only spin perpendicular to airflow produces lift. This reduces to FuelShotModel in 2D.
        double cl = speed < 1e-9 ? 0 : Math.min(0.35,
            FuelShotConfig.LIFT_SLOPE * RADIUS * crossMagnitude / (speed * speed));
        Translation3d acceleration = relative.times(-AERO * FuelShotConfig.DRAG_COEFFICIENT * speed);
        if (crossMagnitude > 1e-9) acceleration = acceleration.plus(
            spinCrossVelocity.times(AERO * cl * speed * speed / crossMagnitude));
        acceleration = acceleration.plus(new Translation3d(0, 0, -GRAVITY));
        setVector(out, 0, vector(s, 3));
        setVector(out, 3, acceleration);
        setVector(out, 6, vector(s, 6).times(-FuelShotConfig.SPIN_DECAY_PER_SECOND));
    }

    private void ground(Ball ball, double dt) {
        if (ball.state[2] > RADIUS) return;
        ball.state[2] = RADIUS;
        contact(ball, new Translation3d(0, 0, 1));
        if (ball.state[5] > 0.15) return;
        ball.state[5] = 0;
        // Weight supplies the normal impulse between impacts. Friction acts on contact velocity,
        // not centre velocity, so backspin transfers angular momentum into horizontal motion.
        friction(ball, new Translation3d(0, 0, 1), MASS * GRAVITY * dt);
        double speed = Math.hypot(ball.state[3], ball.state[4]);
        double slip = contactVelocity(ball, new Translation3d(0, 0, 1)).getNorm();
        if (slip < 0.03 && speed > 0) {
            double scale = Math.max(0, 1 - ROLLING_RESISTANCE * GRAVITY * dt / speed);
            ball.state[3] *= scale;
            ball.state[4] *= scale;
            ball.state[6] = -ball.state[4] / RADIUS;
            ball.state[7] = ball.state[3] / RADIUS;
        }
        // Torsional carpet friction also stops pure vertical spin.
        ball.state[8] *= Math.exp(-3 * dt);
    }

    private void walls(Ball ball) {
        boundary(ball, 0, RADIUS, 1);
        boundary(ball, 0, FieldConstants.FIELD_LENGTH - RADIUS, -1);
        boundary(ball, 1, RADIUS, 1);
        boundary(ball, 1, FieldConstants.FIELD_WIDTH - RADIUS, -1);
    }

    private void boundary(Ball ball, int axis, double limit, double normal) {
        if ((ball.state[axis] - limit) * normal >= 0) return;
        ball.state[axis] = limit;
        contact(ball, axis == 0 ? new Translation3d(normal, 0, 0) : new Translation3d(0, normal, 0));
    }

    private boolean score(Ball ball, Translation3d previous) {
        double plane = ShotModelConstants.HUB_RIM_HEIGHT_METERS + RADIUS;
        if (previous.getZ() < plane || ball.state[2] > plane || ball.state[5] >= 0) return false;
        double fraction = (previous.getZ() - plane) / (previous.getZ() - ball.state[2]);
        Translation3d crossing = previous.plus(ball.position().minus(previous).times(fraction));
        double clearance = OPENING_HALF - RADIUS;
        for (var center : List.of(FieldConstants.BLUE_HUB_CENTER, FieldConstants.RED_HUB_CENTER)) {
            if (Math.abs(crossing.getX() - center.getX()) <= clearance
                    && Math.abs(crossing.getY() - center.getY()) <= clearance) return true;
        }
        return false;
    }

    /** Four solid wall slabs approximate the existing arena's square hubs and open top. */
    private void hub(Ball ball, double x, double y) {
        box(ball, x-HUB_HALF, x-OPENING_HALF, y-HUB_HALF, y+HUB_HALF);
        box(ball, x+OPENING_HALF, x+HUB_HALF, y-HUB_HALF, y+HUB_HALF);
        box(ball, x-OPENING_HALF, x+OPENING_HALF, y-HUB_HALF, y-OPENING_HALF);
        box(ball, x-OPENING_HALF, x+OPENING_HALF, y+OPENING_HALF, y+HUB_HALF);
    }

    private void box(Ball ball, double minX, double maxX, double minY, double maxY) {
        double[] min = {minX, minY, 0}, max = {maxX, maxY, ShotModelConstants.HUB_RIM_HEIGHT_METERS};
        double[] delta = new double[3];
        double squared = 0;
        for (int i = 0; i < 3; i++) {
            delta[i] = ball.state[i] - Math.max(min[i], Math.min(max[i], ball.state[i]));
            squared += delta[i] * delta[i];
        }
        if (squared >= RADIUS * RADIUS) return;
        Translation3d normal;
        double penetration;
        if (squared > 1e-12) {
            double distance = Math.sqrt(squared);
            normal = new Translation3d(delta[0]/distance, delta[1]/distance, delta[2]/distance);
            penetration = RADIUS - distance;
        } else {
            // Embedded centre: expel through the nearest face rather than divide by zero.
            int axis = 0;
            double sign = -1, nearest = Double.POSITIVE_INFINITY;
            for (int i = 0; i < 3; i++) {
                double low = ball.state[i] - min[i], high = max[i] - ball.state[i];
                if (low < nearest) { nearest = low; axis = i; sign = -1; }
                if (high < nearest) { nearest = high; axis = i; sign = 1; }
            }
            double[] n = new double[3]; n[axis] = sign;
            normal = new Translation3d(n[0], n[1], n[2]);
            penetration = RADIUS + nearest;
        }
        setVector(ball.state, 0, ball.position().plus(normal.times(penetration)));
        contact(ball, normal);
    }

    private static Translation3d contactVelocity(Ball ball, Translation3d normal) {
        return ball.velocity().plus(cross(ball.spin(), normal.times(-RADIUS)));
    }

    private static void contact(Ball ball, Translation3d normal) {
        double incoming = dot(ball.velocity(), normal);
        if (incoming >= 0) return;
        double restitution = incoming < -0.2 ? RESTITUTION : 0;
        double impulse = -(1 + restitution) * MASS * incoming;
        setVector(ball.state, 3, ball.velocity().plus(normal.times(impulse / MASS)));
        friction(ball, normal, impulse);
    }

    private static void friction(Ball ball, Translation3d normal, double normalImpulse) {
        Translation3d slip = contactVelocity(ball, normal);
        slip = slip.minus(normal.times(dot(slip, normal)));
        double speed = slip.getNorm();
        if (speed < 1e-9) return;
        double impulse = Math.min(SLIDING_FRICTION * normalImpulse,
            speed / (1 / MASS + RADIUS * RADIUS / INERTIA));
        Translation3d tangentImpulse = slip.times(-impulse / speed);
        setVector(ball.state, 3, ball.velocity().plus(tangentImpulse.div(MASS)));
        setVector(ball.state, 6, ball.spin().plus(cross(normal.times(-RADIUS), tangentImpulse).div(INERTIA)));
    }

    private static void collide(Ball first, Ball second) {
        Translation3d delta = second.position().minus(first.position());
        double distance = delta.getNorm();
        if (distance >= 2 * RADIUS) return;
        Translation3d normal = distance < 1e-9 ? new Translation3d(1, 0, 0) : delta.div(distance);
        Translation3d correction = normal.times((2 * RADIUS - distance) / 2);
        setVector(first.state, 0, first.position().minus(correction));
        setVector(second.state, 0, second.position().plus(correction));
        double closing = dot(second.velocity().minus(first.velocity()), normal);
        if (closing >= 0) return;
        double impulse = -(1 + RESTITUTION) * closing * MASS / 2;
        Translation3d j = normal.times(impulse);
        Translation3d relative = second.velocity().plus(cross(second.spin(), normal.times(-RADIUS)))
            .minus(first.velocity().plus(cross(first.spin(), normal.times(RADIUS))));
        Translation3d slip = relative.minus(normal.times(dot(relative, normal)));
        if (slip.getNorm() > 1e-9) {
            double friction = Math.min(SLIDING_FRICTION * impulse,
                slip.getNorm() / (2 / MASS + 2 * RADIUS * RADIUS / INERTIA));
            Translation3d tangent = slip.times(-friction / slip.getNorm());
            j = j.plus(tangent);
            Translation3d angularChange = cross(normal.times(-RADIUS), tangent).div(INERTIA);
            setVector(first.state, 6, first.spin().plus(angularChange));
            setVector(second.state, 6, second.spin().plus(angularChange));
        }
        setVector(first.state, 3, first.velocity().minus(j.div(MASS)));
        setVector(second.state, 3, second.velocity().plus(j.div(MASS)));
    }

    public static Translation3d cross(Translation3d a, Translation3d b) {
        return new Translation3d(a.getY()*b.getZ()-a.getZ()*b.getY(),
            a.getZ()*b.getX()-a.getX()*b.getZ(), a.getX()*b.getY()-a.getY()*b.getX());
    }
    private static double dot(Translation3d a, Translation3d b) {
        return a.getX()*b.getX() + a.getY()*b.getY() + a.getZ()*b.getZ();
    }
    private static Translation3d vector(double[] s, int offset) {
        return new Translation3d(s[offset], s[offset+1], s[offset+2]);
    }
    private static void setVector(double[] s, int offset, Translation3d v) {
        s[offset] = v.getX(); s[offset+1] = v.getY(); s[offset+2] = v.getZ();
    }
    private static void requireFinite(Translation3d v) {
        if (!Double.isFinite(v.getX()) || !Double.isFinite(v.getY()) || !Double.isFinite(v.getZ()))
            throw new IllegalArgumentException("Fuel vectors must be finite");
    }
}
