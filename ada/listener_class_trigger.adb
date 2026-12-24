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


--  The ROS 2 demo listener, as a type derived from Crom.Component, woken by its data.
--
--  Reads example_interfaces/msg/String from /chatter_1 and /chatter_2, whoever writes them:
--  other CROM components through shared memory, or ROS 2 nodes through cromd. Its activity
--  has no clock: it runs as soon as a message comes on either topic (D-156, D-161), and its
--  task sleeps in between.
--
--      listener_class_trigger_ada        until Ctrl-C
--      listener_class_trigger_ada 4      stop after 4 runs

with Ada.Command_Line;
with Ada.Exceptions;
with Ada.Strings.Unbounded;
with Ada.Text_IO;
with Crom.Activities;
with Example_Interfaces.String_Msg;
with Example_Interfaces.String_Msg.Topics;

procedure Listener_Class_Trigger is

   package Strings renames Example_Interfaces.String_Msg.Topics;

   procedure Print_1 (Message : Example_Interfaces.String_Msg.Message; Info : Crom.Sample_Info) is
      pragma Unreferenced (Info);
   begin
      Ada.Text_IO.Put_Line ("I heard on /chatter_1: [" & Ada.Strings.Unbounded.To_String (Message.data) & "]");
      Ada.Text_IO.Flush;
   end Print_1;

   procedure Print_2 (Message : Example_Interfaces.String_Msg.Message; Info : Crom.Sample_Info) is
      pragma Unreferenced (Info);
   begin
      Ada.Text_IO.Put_Line ("I heard on /chatter_2: [" & Ada.Strings.Unbounded.To_String (Message.data) & "]");
      Ada.Text_IO.Flush;
   end Print_2;

   procedure Drain_1 is new Strings.Drain (Print_1);
   procedure Drain_2 is new Strings.Drain (Print_2);

   package Listeners is

      type Listener;

      type Listen_Step (Node : not null access Listener) is new Crom.Activities.Step_Handler with null record;
      overriding procedure On_Step (H : in out Listen_Step; C : in out Crom.Cycle);

      type Listener is new Crom.Component with record
         Chatter_1, Chatter_2 : Strings.Input;
         Listening            : aliased Listen_Step (Listener'Access);
         Listen               : Crom.Activities.Activity;
      end record;

      procedure Create (Node : in out Listener; Runs : Natural);

   end Listeners;

   package body Listeners is

      procedure Create (Node : in out Listener; Runs : Natural) is
         Inputs   : Crom.Activities.Port_Set;
         Schedule : Crom.Schedule := Crom.On_New_Data;
      begin
         Node.Create ("listener");
         Strings.Connect (Node.Chatter_1, Node, "/chatter_1");
         Strings.Connect (Node.Chatter_2, Node, "/chatter_2");
         Crom.Activities.Own (Inputs, Node.Chatter_1);
         Crom.Activities.Own (Inputs, Node.Chatter_2);
         Schedule.Max_Cycles := Runs;
         Node.Listen.Create (Node, "listen", Schedule, Inputs, Node.Listening'Access);
      end Create;

      --  Every message that came on both topics since its last run.
      overriding procedure On_Step (H : in out Listen_Step; C : in out Crom.Cycle) is
         pragma Unreferenced (C);
         Count : Natural;
      begin
         Drain_1 (H.Node.Chatter_1, Count);
         Drain_2 (H.Node.Chatter_2, Count);
      end On_Step;

   end Listeners;

   Node    : Listeners.Listener;
   Runs    : Natural := 0;
   Reports : Crom.Activities.Report_List (1 .. 1);
begin
   Crom.Init;
   if Ada.Command_Line.Argument_Count > 0 then
      begin
         Runs := Natural'Value (Ada.Command_Line.Argument (1));
      exception
         when Constraint_Error => null;
      end;
   end if;
   Listeners.Create (Node, Runs);
   Crom.Activities.Run (Node, Reports);
exception
   when Error : others =>
      Ada.Text_IO.Put_Line
        (Ada.Text_IO.Standard_Error, "listener_class_trigger: " & Ada.Exceptions.Exception_Message (Error));
      Ada.Command_Line.Set_Exit_Status (1);
end Listener_Class_Trigger;
