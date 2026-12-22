--  Copyright 2026 Intelligent Robotics Lab
--
--  Licensed under the Apache License, Version 2.0 (the "License");
--  you may not use this file except in compliance with the License.
--  You may obtain a copy of the License at
--
--      http://www.apache.org/licenses/LICENSE-2.0
--
--  Unless required by applicable law or agreed to in writing, software
--  distributed under the License is distributed on an "AS IS" BASIS,
--  WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
--  See the License for the specific language governing permissions and
--  limitations under the License.

--  A large state shared by two activities: `ros2 run crom_examples costmap_guard_ada`.
--
--  A costmap of 200 x 200 cells, too large to copy in every cycle as a Shared would. Two
--  activities of one component use it in place, each in a task CROM makes:
--
--      map,      5 Hz:   paints a row of obstacles in every cycle
--      control, 100 Hz:  looks at the cell under the robot (real time if the system allows)
--
--  The costmap is guarded (Crom.Activities.Guarded_States): it is reached only through
--  Use_State, which holds it. If control waits for it while map paints, map runs at the
--  priority of control until it lets go, so control waits only for the painting. Only map
--  and control may use it; nobody writes a protected object for it.
--
--      costmap_guard_ada         until Ctrl-C
--      costmap_guard_ada 10      stop after 10 rows
--
--  `crom ps` shows, for each activity, how many times it waited for the costmap, its
--  longest wait and the longest it held it. The most it is held is declared (Set_Max_Hold):
--  `crom check` counts it as the blocking of control.

with Ada.Command_Line;
with Ada.Exceptions;
with Ada.Strings.Fixed;
with Ada.Text_IO;
with Crom.Activities;
with Crom.Activities.Guarded_States;
with Interfaces;

procedure Costmap_Guard is

   use type Interfaces.Unsigned_64;

   Side : constant := 200;
   type Costmap is array (0 .. Side * Side - 1) of Interfaces.Unsigned_8;
   package Costmaps is new Crom.Activities.Guarded_States (Costmap);

   function Image (N : Interfaces.Unsigned_64) return String is
     (Ada.Strings.Fixed.Trim (Interfaces.Unsigned_64'Image (N), Ada.Strings.Left));

   --  One line at a time: the activities print from their own tasks.
   protected Console is
      procedure Say (Line : String);
   end Console;

   protected body Console is
      procedure Say (Line : String) is
      begin
         Ada.Text_IO.Put_Line (Line);
         Ada.Text_IO.Flush;
      end Say;
   end Console;

   Grid   : Costmaps.Guarded;
   Checks : Interfaces.Unsigned_64 := 0 with Atomic;
   Rows   : Interfaces.Unsigned_64 := 0;

   --  Inside, only the painting: anything slow goes before or after.
   type Paint is new Costmaps.Work with record
      Row : Natural := 0;
   end record;
   overriding procedure On_State (W : in out Paint; S : in out Costmap);
   overriding procedure On_State (W : in out Paint; S : in out Costmap) is
   begin
      S (W.Row * Side .. (W.Row + 1) * Side - 1) := (others => 100);
   end On_State;

   --  Inside, only what is needed: the cost of one cell, copied out.
   type Look is new Costmaps.Work with record
      Row  : Natural := 0;
      Cost : Interfaces.Unsigned_8 := 0;
   end record;
   overriding procedure On_State (W : in out Look; S : in out Costmap);
   overriding procedure On_State (W : in out Look; S : in out Costmap) is
   begin
      W.Cost := S (W.Row * Side + Side / 2);
   end On_State;

   type Map_Step is new Crom.Activities.Step_Handler with null record;
   overriding procedure On_Step (H : in out Map_Step; C : in out Crom.Cycle);
   overriding procedure On_Step (H : in out Map_Step; C : in out Crom.Cycle) is
      pragma Unreferenced (H);
      N : constant Interfaces.Unsigned_64 := Crom.Number (C);
      P : Paint;
   begin
      P.Row := Natural ((N - 1) mod Side);
      Costmaps.Use_State (Grid, P);
      Console.Say ("Map " & Image (N) & ": row" & Natural'Image (P.Row) & " painted, " & Image (Checks) & " checks so far");
      if Rows /= 0 and then N >= Rows then
         Crom.Stop (C);
      end if;
   end On_Step;

   type Control_Step is new Crom.Activities.Step_Handler with null record;
   overriding procedure On_Step (H : in out Control_Step; C : in out Crom.Cycle);
   overriding procedure On_Step (H : in out Control_Step; C : in out Crom.Cycle) is
      pragma Unreferenced (H);
      use type Interfaces.Unsigned_8;
      N : constant Interfaces.Unsigned_64 := Crom.Number (C);
      L : Look;
   begin
      L.Row := Natural ((N / 20) mod Side);
      Costmaps.Use_State (Grid, L);
      if L.Cost >= 100 and then N mod 100 = 0 then
         Console.Say ("Control " & Image (N) & ": obstacle under the robot");
      end if;
      Checks := Checks + 1;
   end On_Step;

   Base             : Crom.Component;
   Mapping          : aliased Map_Step;
   Controlling      : aliased Control_Step;
   Map_Ports        : Crom.Activities.Port_Set;
   Control_Ports    : Crom.Activities.Port_Set;
   Map, Control     : aliased Crom.Activities.Activity;
   Control_Schedule : Crom.Schedule := Crom.Hz (100.0);
   Reports          : Crom.Activities.Report_List (1 .. 2);
   Stats            : Costmaps.Stats;

begin
   Crom.Init;
   for I in 1 .. Ada.Command_Line.Argument_Count loop
      begin
         Rows := Interfaces.Unsigned_64'Value (Ada.Command_Line.Argument (I));
         exit when Rows > 0;
      exception
         when Constraint_Error => null;
      end;
   end loop;
   Crom.Create (Base, "base");
   Map.Create (Base, "map", Crom.Hz (5.0), Map_Ports, Mapping'Access);
   Control_Schedule.Realtime := Crom.If_Permitted;
   Control.Create (Base, "control", Control_Schedule, Control_Ports, Controlling'Access);
   --  All its memory now; map and control use it, nobody else while they run.
   Costmaps.Create (Grid, "costmap", (others => 0), (Map'Unchecked_Access, Control'Unchecked_Access));
   --  Painting a row never takes 1 ms: a longer hold is counted and said.
   Costmaps.Set_Max_Hold (Grid, 0.001);
   --  Both run until one ends (here, map): the other ends with it.
   Crom.Activities.Run (Base, (Map'Unchecked_Access, Control'Unchecked_Access), Crom.Activities.No_Sequences, Reports);
   Stats := Costmaps.Statistics (Grid);
   Console.Say
     ("Stopped: " & Image (Reports (1).Steps) & " rows, " & Image (Reports (2).Steps) & " checks; the costmap was used "
      & Image (Stats.Uses) & " times, waited for " & Image (Stats.Waits) & " times (longest"
      & Integer'Image (Integer (Stats.Max_Wait * 1_000_000)) & "us), held over its most "
      & Image (Stats.Hold_Overruns) & " times");
exception
   when Error : others =>
      Ada.Text_IO.Put_Line
        (Ada.Text_IO.Standard_Error, "costmap_guard: " & Ada.Exceptions.Exception_Message (Error));
      Ada.Command_Line.Set_Exit_Status (1);
end Costmap_Guard;
