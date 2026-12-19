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

--  Components that live as one: `ros2 run crom_examples group_ada`.
--
--  A robot leads; its base and its arm follow it, each with its own code for the
--  transitions. Going up the robot goes first and then the base and the arm; going down,
--  the other way round. If one refuses to go up, the ones that went are taken back.
--
--  The arm refuses to be activated the first time: it is not calibrated yet. So the
--  group starts inactive, and is taken further from outside:
--
--      crom lifecycle set /robot activate
--      crom lifecycle set /robot shutdown

with Ada.Characters.Handling;
with Ada.Command_Line;
with Ada.Exceptions;
with Ada.Strings.Fixed;
with Ada.Text_IO;
with Crom;
with Interfaces;

procedure Group is

   use type Crom.Lifecycle_State;

   function Name_Of (T : Crom.Transition) return String is
     (Ada.Characters.Handling.To_Lower (Crom.Transition'Image (T)));

   --  The code of a member: it says what it is asked, and accepts.
   type Member (Who : access constant String) is new Crom.Transition_Handler with null record;

   overriding function On_Transition (M : in out Member; T : Crom.Transition) return Boolean;

   overriding function On_Transition (M : in out Member; T : Crom.Transition) return Boolean is
   begin
      Ada.Text_IO.Put_Line (M.Who.all & ": " & Name_Of (T));
      return True;
   end On_Transition;

   --  The arm refuses to be activated until it is calibrated.
   type Arm_Code is new Crom.Transition_Handler with record
      Calibrated : Boolean := False;
   end record;

   overriding function On_Transition (A : in out Arm_Code; T : Crom.Transition) return Boolean;

   overriding function On_Transition (A : in out Arm_Code; T : Crom.Transition) return Boolean is
      use type Crom.Transition;
   begin
      Ada.Text_IO.Put_Line ("arm: " & Name_Of (T));
      if T = Crom.Activate and then not A.Calibrated then
         A.Calibrated := True;
         Ada.Text_IO.Put_Line ("arm: not calibrated yet: refused (calibrated now)");
         return False;
      end if;
      return True;
   end On_Transition;

   Robot_Name : aliased constant String := "robot";
   Base_Name  : aliased constant String := "base";
   Robot_Code : aliased Member (Robot_Name'Access);
   Base_Code  : aliased Member (Base_Name'Access);
   Arm        : aliased Arm_Code;

   Robot, Base, The_Arm : Crom.Component;
   Report : Crom.Run_Report;

   procedure Step (C : in out Crom.Cycle) is
   begin
      Ada.Text_IO.Put_Line
        ("robot: cycle " & Ada.Strings.Fixed.Trim (Interfaces.Unsigned_64'Image (Crom.Number (C)), Ada.Strings.Left));
   end Step;

   procedure Run is new Crom.Run_Alone (Step);
begin
   Crom.Init;
   Crom.Create (Robot, "robot");
   Crom.Create (Base, "base");
   Crom.Create (The_Arm, "arm");
   Crom.Follow_With (Base, Robot, Base_Code'Access);
   Crom.Follow_With (The_Arm, Robot, Arm'Access);

   --  Configured by hand; the cycles of the robot try to activate it, and the arm says no.
   if not Crom.Make_Transition (Robot, Crom.Configure, Robot_Code'Access) then
      raise Program_Error with "the robot could not be configured";
   end if;
   Ada.Text_IO.Put_Line ("Waiting to be activated: crom lifecycle set /robot activate");
   Run (Robot, Crom.Hz (2.0), Report);
   --  Ended another way (Ctrl-C): the group is shut down all the same, in order.
   if Crom.State (Robot) /= Crom.Finalized then
      --  Going down it is always made.
      if not Crom.Make_Transition (Robot, Crom.Shutdown, Robot_Code'Access) then
         raise Program_Error with "the robot could not be shut down";
      end if;
   end if;
   Ada.Text_IO.Put_Line
     ("Stopped: " & Ada.Strings.Fixed.Trim (Interfaces.Unsigned_64'Image (Report.Steps), Ada.Strings.Left) & " cycles");
exception
   when Error : others =>
      Ada.Text_IO.Put_Line (Ada.Text_IO.Standard_Error, "group: " & Ada.Exceptions.Exception_Message (Error));
      Ada.Command_Line.Set_Exit_Status (1);
end Group;
