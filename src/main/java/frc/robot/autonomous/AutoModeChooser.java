package frc.robot.autonomous;

import org.wpilib.tunable.Selectable;
import org.wpilib.command2.Command;
import java.util.function.BiFunction;

/** Primary competition paths plus a clearly labeled backup. */
public class AutoModeChooser {
    private final Selectable<Command> autoChooser = new Selectable<>();

    public AutoModeChooser(AutoCommands factory, BiFunction<String, Boolean, Command> competitionAuto, Command backup) {
        var choices = new java.util.LinkedHashMap<String, Command>();
        choices.put("Blue Left", competitionAuto.apply("non-human", false));
        choices.put("Blue Center", competitionAuto.apply("hub", false));
        choices.put("Blue Right", competitionAuto.apply("human", false));
        choices.put("Red Left", competitionAuto.apply("non-human", true));
        choices.put("Red Center", competitionAuto.apply("hub", true));
        choices.put("Red Right", competitionAuto.apply("human", true));
        // Name each auto after its choice so the selected one is identifiable in logs and tests.
        choices.replaceAll((name, command) -> command.withName(name));
        choices.forEach(autoChooser::add);
        autoChooser.addDefault("Blue Center", choices.get("Blue Center"));
        autoChooser.add("Backup - Back Up and Shoot", backup.withName("Backup - Back Up and Shoot"));
        autoChooser.add("Idle", factory.getNoAuto().withName("Idle"));
    }

    public Selectable<Command> getAutoChooser() { return autoChooser; }
}
