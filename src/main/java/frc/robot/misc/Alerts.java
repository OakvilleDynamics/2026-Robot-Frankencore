package frc.robot.misc;

import org.wpilib.util.Alert;
import org.wpilib.util.Alert.Level;

public class Alerts {
  // Git alert for when there are uncommitted changes in the repo
  public static Alert gitDirtyAlert =
      new Alert(
          "GitDirty",
          "There are uncommitted changes made to the repository! Please create a commit with all changes as soon as possible!",
          Level.MEDIUM);

  // Git alert for when you are not on the "main" branch
  public static Alert gitMainBranchAlert =
      new Alert(
          "GitMainBranch",
          "You are not on the \"main\" branch. Please merge your changes with the \"main\" branch as soon as possible.",
          Level.MEDIUM);

  // Git alert for when you are on an event branch
  public static Alert gitEventBranchAlert =
      new Alert(
          "GitEventBranch",
          "You are on an \"event\" branch. Please test any new code on a practice field, and merge changes into \"main\" when possible.",
          Level.LOW);

  // Storage alert for drive not being found
  public static Alert storageMissingAlert =
      new Alert(
          "StorageMissing",
          "You are missing the storage device to log all the matches on the RIO! Ensure this is plugged in! No match data will be saved.",
          Level.HIGH);

  // Storage alert for low drive space
  public static Alert storageLowAlert =
      new Alert(
          "StorageLow",
          "The storage device logging match data is critically low! Offload matches to continue logging matches.",
          Level.MEDIUM);
}
