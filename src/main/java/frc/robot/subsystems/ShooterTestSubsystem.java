package frc.robot.subsystems;

import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkMaxConfig;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.interpolation.InterpolatingDoubleTreeMap;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.AnalogInput;
import edu.wpi.first.wpilibj.motorcontrol.VictorSP;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.ShooterConstants;
import frc.robot.Constants.targetLock;
import frc.robot.subsystems.Swerve.DriveTrain;

public class ShooterTestSubsystem extends SubsystemBase {

    // -------------------------------------------------------------------------
    // Donanım
    // -------------------------------------------------------------------------
    private final AnalogInput hoodPotInput = new AnalogInput(ShooterConstants.hoodPotPort);
    private final VictorSP    hoodMotor    = new VictorSP(ShooterConstants.hoodMotorPWM);

    private final SparkMax masterNeo = new SparkMax(ShooterConstants.masterNeoCanID, MotorType.kBrushless);
    private final SparkMax follower1 = new SparkMax(ShooterConstants.follower1NeoCanID, MotorType.kBrushless);
    private final SparkMax follower2 = new SparkMax(ShooterConstants.follower2NeoCanID, MotorType.kBrushless);
    private final SparkClosedLoopController shooterPID;

    private final InterpolatingDoubleTreeMap hoodMap        = new InterpolatingDoubleTreeMap();
    private final InterpolatingDoubleTreeMap velocityTable  = new InterpolatingDoubleTreeMap();

    /**
     * FIX — Sabit kFlightTimePerMeter yerine mesafeye göre interpolasyon tablosu.
     *
     * Gerekçe: Farklı mesafelerde farklı RPM ve hood açısı kullanılır.
     * Dolayısıyla topun yay süresi mesafeyle doğrusal değil — kısa mesafede
     * top daha dik çıkar ve daha kısa sürer, uzakta daha yatık çıkar ve daha
     * uzun sürer. Bu tablo mekanik ekiple ölçülerek kalibre edilmelidir.
     *
     * Kalibrasyon yöntemi:
     *   1. Robotu sabit bir mesafeye koy, atan, yavaş çekim videosundan süreyi ölç.
     *   2. Her mesafe için 3–5 atış ortalamasını kullan.
     *   3. Aşağıdaki değerleri ölçüm sonuçlarıyla güncelle.
     */
    private final InterpolatingDoubleTreeMap flightTimeTable = new InterpolatingDoubleTreeMap();

    /**
     * Lateral (yana) hız kompanzasyon ağırlığı.
     * Robot yana kayarken topun "sürüklenme" etkisi ne kadar yansıtılsın.
     * 0 = kompanzasyon yok, 1 = tam kompanzasyon. Genellikle 0.2–0.4 iyi çalışır.
     */
    private static final double kLateralWeight = 0.3;

    /**
     * Radial (öne/arkaya) hız kompanzasyon ağırlığı.
     * Robot hub'a yaklaşırken/uzaklaşırken mesafe offseti ne kadar olsun.
     * 1.0 = tam fiziksel kompanzasyon.
     */
    private static final double kRadialWeight = 1.0;

    private static final double kMinDistance = 1.5;
    private static final double kMaxDistance = 7.0;

    // -------------------------------------------------------------------------
    // Durum
    // -------------------------------------------------------------------------
    private double  targetRPM        = 0;
    private boolean isShooterRunning = false;

    /**
     * true iken periodic(), hood PID setpoint'ini ve targetRPM'i EZMEZ.
     * setDynamicTarget() bu bayrağı açar, disablePID() kapatır.
     */
    private boolean dynamicMode = false;

    // -------------------------------------------------------------------------
    // Swerve
    // -------------------------------------------------------------------------
    private final DriveTrain m_driveTrain;

    // -------------------------------------------------------------------------
    // Potansiyometre Sabitleri
    // -------------------------------------------------------------------------
    private static final double kMinPotValue     = 4.0;
    private static final double kMaxPotValue     = 4007.0;
    private static final double kPotTotalDegrees = 270.0;
    private static final double kHoodAngleOffset = 30.0;

    // -------------------------------------------------------------------------
    // Hood PID
    // -------------------------------------------------------------------------
    private final PIDController hoodPID = new PIDController(0.1, 0.0, 0.001);
    private static final double kAngleTolerance = 1.5;
    private boolean pidEnabled = false;

    // =========================================================================
    // Constructor
    // =========================================================================
    public ShooterTestSubsystem(DriveTrain driveTrain) {
        this.m_driveTrain = driveTrain;
        this.shooterPID   = masterNeo.getClosedLoopController();

        hoodMotor.setInverted(true);
        hoodPID.setTolerance(kAngleTolerance);

        setupMap();
        configureShooterMotors();
    }

    private void configureShooterMotors() {
        SparkMaxConfig config = new SparkMaxConfig();
        config.closedLoop
            .p(0.00042)
            .i(0)
            .d(0.00004)
            .outputRange(-1, 1);
        config.inverted(true);
        config.closedLoop.feedForward.kV(0.000202);
        config.closedLoopRampRate(0.1);
        masterNeo.configure(config, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

        SparkMaxConfig followConfig = new SparkMaxConfig();
        followConfig.follow(11);
        follower1.configure(followConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
        follower2.configure(followConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
    }

    // =========================================================================
    // Interpolasyon Tabloları
    // =========================================================================
    private void setupMap() {
        // Hood açısı tablosu (mesafe m → derece)
        hoodMap.put(1.0,  3.0);
        hoodMap.put(2.0,  6.0);
        hoodMap.put(3.0, 15.70);
        hoodMap.put(4.0, 18.5);
        hoodMap.put(5.0, 30.0);
        hoodMap.put(6.0, 30.0);
        hoodMap.put(7.0, 30.0);

        // Atış hızı tablosu (mesafe m → RPM)
        velocityTable.put(1.0, 2700.0);
        velocityTable.put(2.0, 2700.0);
        velocityTable.put(3.0, 3000.0);
        velocityTable.put(4.0, 3200.0);
        velocityTable.put(5.0, 3500.0);
        velocityTable.put(6.0, 3700.0);
        velocityTable.put(7.0, 4500.0);

        // FIX — Uçuş süresi tablosu (mesafe m → saniye)
        // Mekanik ekiple kalibre edilmesi gereken değerler.
        // Başlangıç tahmini: kısa mesafede top daha dik → daha kısa süre,
        // uzak mesafede daha yatık → daha uzun süre.
        flightTimeTable.put(1.0, 0.15);
        flightTimeTable.put(2.0, 0.22);
        flightTimeTable.put(3.0, 0.30);
        flightTimeTable.put(4.0, 0.38);
        flightTimeTable.put(5.0, 0.46);
        flightTimeTable.put(6.0, 0.54);
        flightTimeTable.put(7.0, 0.62);
    }

    // =========================================================================
    // Sensör Okuma
    // =========================================================================

    public double getHoodCurrentAngle() {
        double raw   = (double) hoodPotInput.getValue();
        double angle = (raw - kMinPotValue) * kPotTotalDegrees / (kMaxPotValue - kMinPotValue);
        angle -= kHoodAngleOffset;
        return angle;
    }

    /**
     * Hub lokasyonu — blue-origin koordinatında.
     * DriveTrain ile aynı koordinat sistemini kullanır.
     */
    private Translation2d getHubLocation() {
        return new Translation2d(targetLock.targetXBlue, targetLock.targetYBlue);
    }

    public double getDistanceToHub() {
        return m_driveTrain.getPose().getTranslation().getDistance(getHubLocation());
    }

    public double getTargetAngle() {
        return hoodMap.get(getDistanceToHub());
    }

    // =========================================================================
    // PID Kontrol
    // =========================================================================

    /** Statik mod — mesafeye göre sabit setpoint. */
    public void enablePID() {
        dynamicMode = false;
        hoodPID.setSetpoint(getTargetAngle());
        pidEnabled = true;
    }

    /** Hood motorunu durdurur, her iki modu da sıfırlar. */
    public void disablePID() {
        pidEnabled  = false;
        dynamicMode = false;
        hoodMotor.set(0.0);
        hoodPID.reset();
    }

    public boolean isAtTarget() {
        return hoodPID.atSetpoint();
    }

    public void setHoodSpeed() {
        disablePID();
        hoodMotor.set(0.3);
    }

    // =========================================================================
    // Periodic
    // =========================================================================
    @Override
    public void periodic() {
        double currentAngle = getHoodCurrentAngle();
        double distance     = getDistanceToHub();

        double targetAngle;
        if (!dynamicMode) {
            targetAngle = getTargetAngle();
            targetRPM   = velocityTable.get(distance);
            if (pidEnabled) hoodPID.setSetpoint(targetAngle);
        } else {
            targetAngle = hoodPID.getSetpoint();
        }

        double error = targetAngle - currentAngle;

        if (pidEnabled) {
            double output = MathUtil.clamp(hoodPID.calculate(currentAngle), -0.5, 0.5);
            hoodMotor.set(output);
        }

        double  currentRPM     = masterNeo.getEncoder().getVelocity();
        boolean isShooterReady = Math.abs(currentRPM - targetRPM) < 50.0;
        boolean isHoodReady    = Math.abs(currentAngle - targetAngle) < kAngleTolerance;
        boolean isShootReady   = isShooterReady && isHoodReady;

        SmartDashboard.putNumber ("Hood/Mevcut Aci",        currentAngle);
        SmartDashboard.putNumber ("Hood/Hedef Aci",         targetAngle);
        SmartDashboard.putNumber ("Hood/Hub Mesafesi (m)",  distance);
        SmartDashboard.putNumber ("Hood/Hata (°)",          error);
        SmartDashboard.putNumber ("Hood/Motor Cikisi",      hoodMotor.get());
        SmartDashboard.putNumber ("Hood/Offset (°)",        kHoodAngleOffset);
        SmartDashboard.putBoolean("Hood/Hedefe Ulasti",     isAtTarget());
        SmartDashboard.putBoolean("Hood/PID Aktif",         pidEnabled);
        SmartDashboard.putBoolean("Hood/Dinamik Mod",       dynamicMode);
        SmartDashboard.putBoolean("Shooter/isShootReady",   isShootReady);
        SmartDashboard.putBoolean("Shooter/Hiz Tamam",      isShooterReady);
        SmartDashboard.putNumber ("Shooter/Hiz",            currentRPM);
        SmartDashboard.putNumber ("Shooter/Hedef Hiz",      targetRPM);
    }

    // =========================================================================
    // Shooter Kontrol — Statik Mod
    // =========================================================================

    public void shoot() {
        isShooterRunning = true;
        shooterPID.setSetpoint(targetRPM, SparkMax.ControlType.kVelocity);
    }

    public void shootWithTimer() {
        isShooterRunning = true;
        shooterPID.setSetpoint(targetRPM, SparkMax.ControlType.kVelocity);
    }

    public void stopShooter() {
        isShooterRunning = false;
        masterNeo.set(0);
    }

    public boolean isReady() {
        double  currentRPM   = masterNeo.getEncoder().getVelocity();
        double  currentAngle = getHoodCurrentAngle();
        boolean rpmOk        = Math.abs(currentRPM - targetRPM) < 50.0;
        boolean hoodOk       = Math.abs(currentAngle - hoodPID.getSetpoint()) < kAngleTolerance;
        return rpmOk && hoodOk;
    }

    public void toggleShooter() {
        isShooterRunning = !isShooterRunning;
        if (isShooterRunning) {
            shooterPID.setSetpoint(targetRPM, SparkMax.ControlType.kVelocity);
        } else {
            masterNeo.set(0);
        }
    }

    // =========================================================================
    // Dinamik Atış Parametresi Hesabı — Shoot on the Move
    // =========================================================================

    /**
     * Robotun mevcut konumunu VE hızını dikkate alarak kompanse edilmiş
     * hood açısı ve hedef RPM hesaplar.
     *
     * FIX 1 — Senkronizasyon:
     *   Önceki versiyonda fromRobotRelativeSpeeds() burada tekrar çağrılıyordu.
     *   Bu, driveAtTarget()'ın okuduğu "an"dan farklı bir hız anlık görüntüsü
     *   verebiliyordu. Artık DriveTrain.getSnapshotFieldSpeeds() kullanılıyor —
     *   periodic()'te bir kez alınan snapshot her iki metot tarafından paylaşılıyor.
     *
     * FIX 2 — Uçuş süresi:
     *   Önceki versiyonda sabit kFlightTimePerMeter = 0.1 kullanılıyordu.
     *   Bu değer tüm mesafeler için aynıydı; oysa düşük RPM'de yakın mesafeye
     *   atılan top ile yüksek RPM'de uzak mesafeye atılan topun yay süresi farklı.
     *   Artık flightTimeTable'dan mesafeye göre interpolasyon yapılıyor.
     *
     * FIX 3 — Koordinat çerçevesi:
     *   hubDir vektörü ve lateral/radial hız hesabı tamamen field-frame'de.
     *   Robot yönünden bağımsız → driveAtTarget()'ın field-frame hesabıyla tutarlı.
     *
     * Mantık özeti:
     *   1. Statik mesafe: robottan hub'a düz çizgi
     *   2. Uçuş süresi: flightTimeTable'dan interpolasyon
     *   3. Lateral hız (hub'a dik, field-frame cross product) → effectiveDistance artar
     *   4. Radial hız (hub'a dot product) → yaklaşıyorsa azalır, uzaklaşıyorsa artar
     *   5. Hız blend: yavaşken offset sıfıra yaklaşır
     *   6. Efektif mesafeden hoodMap ve velocityTable'a bak
     */
    public ShotParameters getDynamicShotParameters() {

        // ── 1. Snapshot'tan pose ve field-relative hız ────────────────────────
        //   driveAtTarget() ile aynı snapshot → senkron "an"
        Pose2d        currentPose  = m_driveTrain.getPose();
        ChassisSpeeds fieldSpeeds  = m_driveTrain.getSnapshotFieldSpeeds();
        Translation2d hubLocation  = getHubLocation();

        double dx         = hubLocation.getX() - currentPose.getX();
        double dy         = hubLocation.getY() - currentPose.getY();
        double staticDist = Math.hypot(dx, dy);

        double fieldVx    = fieldSpeeds.vxMetersPerSecond;
        double fieldVy    = fieldSpeeds.vyMetersPerSecond;
        double totalSpeed = Math.hypot(fieldVx, fieldVy);

        // ── 2. Hub yönü birim vektörü (field-frame) ───────────────────────────
        double hubDirX = (staticDist > 0.01) ? (dx / staticDist) : 1.0;
        double hubDirY = (staticDist > 0.01) ? (dy / staticDist) : 0.0;

        // ── 3. Lateral hız (field-frame cross product) ────────────────────────
        //   Pozitif: robot hub'a göre sola kayıyor
        //   Robot açısından BAĞIMSIZ — driveAtTarget() ile aynı yöntem
        double lateralVelocity = fieldVx * hubDirY - fieldVy * hubDirX;

        // ── 4. Radial hız (field-frame dot product) ───────────────────────────
        //   Pozitif: hub'a yaklaşıyor → top daha kısa yol
        double radialVelocity = fieldVx * hubDirX + fieldVy * hubDirY;

        // ── 5. FIX — Uçuş süresi tablosundan al (sabit katsayı YOK) ─────────
        double flightTime = flightTimeTable.get(staticDist);

        // ── 6. Efektif mesafe hesabı ──────────────────────────────────────────
        double lateralOffset = Math.abs(lateralVelocity) * flightTime * kLateralWeight;
        double radialOffset  = -radialVelocity * flightTime * kRadialWeight;

        double speedBlend = MathUtil.clamp(totalSpeed / 5.0, 0.0, 1.0);

        double effectiveDistance = staticDist + (lateralOffset + radialOffset) * speedBlend;
        effectiveDistance = MathUtil.clamp(effectiveDistance, kMinDistance, kMaxDistance);

        // ── 7. Tablolardan değer çek ──────────────────────────────────────────
        double dynamicHoodAngle = hoodMap.get(effectiveDistance);
        double dynamicRPM       = velocityTable.get(effectiveDistance);

        // ── 8. SmartDashboard ─────────────────────────────────────────────────
        SmartDashboard.putNumber("DynamicShot/StatikMesafe (m)",     staticDist);
        SmartDashboard.putNumber("DynamicShot/EffektifMesafe (m)",   effectiveDistance);
        SmartDashboard.putNumber("DynamicShot/LateralHiz (m/s)",     lateralVelocity);
        SmartDashboard.putNumber("DynamicShot/RadialHiz (m/s)",      radialVelocity);
        SmartDashboard.putNumber("DynamicShot/UcusSuresi (s)",       flightTime);
        SmartDashboard.putNumber("DynamicShot/LateralOffset (m)",    lateralOffset);
        SmartDashboard.putNumber("DynamicShot/RadialOffset (m)",     radialOffset);
        SmartDashboard.putNumber("DynamicShot/HizBlend",             speedBlend);
        SmartDashboard.putNumber("DynamicShot/HedefHoodAcisi (deg)", dynamicHoodAngle);
        SmartDashboard.putNumber("DynamicShot/HedefRPM",             dynamicRPM);

        return new ShotParameters(dynamicHoodAngle, dynamicRPM);
    }

    /**
     * getDynamicShotParameters() sonucunu doğrudan hood PID'ine ve shooter
     * closed-loop kontrolcüsüne uygular.
     *
     * Kullanım — Command.execute() içinde her döngüde çağrılmalı:
     *
     *   ShotParameters params = shooter.getDynamicShotParameters();
     *   driveTrain.driveAtTarget(xSpeed, ySpeed);  // aynı döngü → aynı snapshot
     *   shooter.setDynamicTarget(params);
     *
     * Bumper bırakıldığında stopShooter() + disablePID() çağrılmalıdır.
     */
    public void setDynamicTarget(ShotParameters params) {
        dynamicMode = true;
        pidEnabled  = true;

        targetRPM = params.targetRPM;

        hoodPID.setSetpoint(params.targetHoodAngle);
        shooterPID.setSetpoint(params.targetRPM, SparkMax.ControlType.kVelocity);
    }

    // =========================================================================
    // ShotParameters
    // =========================================================================
    public static final class ShotParameters {
        public final double targetHoodAngle;
        public final double targetRPM;

        public ShotParameters(double targetHoodAngle, double targetRPM) {
            this.targetHoodAngle = targetHoodAngle;
            this.targetRPM       = targetRPM;
        }
    }

    public void setShooterSpesific() {
        hoodPID.setSetpoint(15.70);
        shooterPID.setSetpoint(2500, SparkMax.ControlType.kVelocity);
    }
}



