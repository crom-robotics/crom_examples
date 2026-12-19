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

--  A program that manages the modes of the system (D-105): `ros2 run crom_examples
--  mode_manager_ada`, beside the rover of `modes.system.yaml`.
--
--  The rules of the system only go down: without the lidar, the robot stops in safe_stop
--  and stays there. This component brings it back: it reads the mode on /crom/mode and,
--  while it is safe_stop, asks for nominal every 3 s and says how it went. Asking never
--  waits, inside the step too; the outcome comes in a later step.

with Ada.Command_Line;
with Ada.Exceptions;
with Ada.Strings.Fixed;
with Ada.Strings.Unbounded;
with Ada.Text_IO;
with Crom.Modes;
with Crom.Topics;
with Interfaces;
with Std_Msgs.String_Msg;

procedure Mode_Manager is

   use Ada.Strings.Unbounded;

   package Strings is new Crom.Topics
     (Std_Msgs.String_Msg.Message, Std_Msgs.String_Msg.Type_Name, Std_Msgs.String_Msg.Encode,
      Std_Msgs.String_Msg.Decode);

   function Image (Value : Interfaces.Unsigned_64) return String is
     (Ada.Strings.Fixed.Trim (Interfaces.Unsigned_64'Image (Value), Ada.Strings.Left));

   procedure Say (Line : String) is
   begin
      Ada.Text_IO.Put_Line (Line);
      Ada.Text_IO.Flush;
   end Say;

   Component : Crom.Component;
   Modes     : Crom.Modes.Modes;
   Asked     : Crom.Modes.Request;
   Asking    : Boolean := False;
   Since     : Natural := 0;
   Mode      : Strings.Input;
   Inputs    : Crom.Input_Set;
   Report    : Crom.Run_Report;

   procedure Step (Cycle : in out Crom.Cycle) is
      Said  : Std_Msgs.String_Msg.Message;
      Found : Boolean;
   begin
      Strings.Get (Mode, Said, Found);
      Since := Since + 1;
      if Asking then
         declare
            Outcome : constant Crom.Modes.Outcome := Asked.Get_Outcome;
         begin
            if Outcome.Ended then
               if Outcome.Reached then
                  Say ("Cycle " & Image (Cycle.Number) & ": back in nominal");
               else
                  Say ("Cycle " & Image (Cycle.Number) & ": not yet, in " & To_String (Outcome.Now) & " ("
                       & To_String (Outcome.Why) & ")");
               end if;
               Asking := False;
            end if;
         end;
      elsif Found and then To_String (Said.data) = "safe_stop" and then Since >= 3 then
         Say ("Cycle " & Image (Cycle.Number) & ": in safe_stop, trying nominal");
         --  Why, for `crom mode log`.
         Modes.Set ("nominal", Asked, Reason => "three cycles in safe_stop");
         Asking := True;
         Since := 0;
      end if;
   end Step;

   procedure Run is new Crom.Run (Step);

begin
   Crom.Init;
   Crom.Create (Component, "mode_manager");
   --  Made before it runs: it has a thread of its own, which sends what the step asks.
   Crom.Modes.Create (Modes, Component);
   Strings.Connect (Mode, Component, "/crom/mode");
   Crom.Watch (Inputs, Mode);
   Say ("Watching the mode of the system");
   Run (Component, Crom.Hz (1.0), Inputs, Report);
exception
   when Error : others =>
      Ada.Text_IO.Put_Line
        (Ada.Text_IO.Standard_Error, "mode_manager: " & Ada.Exceptions.Exception_Message (Error));
      Ada.Command_Line.Set_Exit_Status (1);
end Mode_Manager;
