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


--  The ROS 2 demo talker, in CROM: `ros2 run crom_examples talker_ada`.
--
--  Writes example_interfaces/msg/String on /chatter once per second, in an activity of the
--  component (D-161): a step and when it runs. CROM components read it through shared
--  memory; ROS 2 nodes, through cromd.

with Ada.Command_Line;
with Ada.Exceptions;
with Ada.Strings.Fixed;
with Ada.Strings.Unbounded;
with Ada.Text_IO;
with Crom.Activities;
with Example_Interfaces.String_Msg;
with Example_Interfaces.String_Msg.Topics;

procedure Talker is

   use Ada.Strings.Unbounded;

   package Strings renames Example_Interfaces.String_Msg.Topics;

   package Talkers is

      type Talker;

      type Talk_Step (Node : not null access Talker) is new Crom.Activities.Step_Handler with null record;
      overriding procedure On_Step (H : in out Talk_Step; C : in out Crom.Cycle);

      type Talker is new Crom.Component with record
         Chatter : Strings.Output;
         Count   : Long_Long_Integer := 0;
         Talking : aliased Talk_Step (Talker'Access);
         Talk    : Crom.Activities.Activity;
      end record;

      procedure Create (Node : in out Talker);

   end Talkers;

   package body Talkers is

      procedure Create (Node : in out Talker) is
         Ports : Crom.Activities.Port_Set;
      begin
         Node.Create ("talker");
         Strings.Connect (Node.Chatter, Node, "/chatter");
         --  The output its step writes.
         Crom.Activities.Own (Ports, Node.Chatter);
         Node.Talk.Create (Node, "talk", Crom.Hz (1.0), Ports, Node.Talking'Access);
      end Create;

      overriding procedure On_Step (H : in out Talk_Step; C : in out Crom.Cycle) is
         pragma Unreferenced (C);
         Message : Example_Interfaces.String_Msg.Message;
      begin
         H.Node.Count := H.Node.Count + 1;
         Message.data := To_Unbounded_String
           ("Hello World: " & Ada.Strings.Fixed.Trim (Long_Long_Integer'Image (H.Node.Count), Ada.Strings.Left));
         Ada.Text_IO.Put_Line ("Publishing: '" & To_String (Message.data) & "'");
         Ada.Text_IO.Flush;
         Strings.Set (H.Node.Chatter, Message);
      end On_Step;

   end Talkers;

   Node    : Talkers.Talker;
   Reports : Crom.Activities.Report_List (1 .. 1);
begin
   Crom.Init;
   Talkers.Create (Node);
   Crom.Activities.Run (Node, Reports);
exception
   when Error : others =>
      Ada.Text_IO.Put_Line (Ada.Text_IO.Standard_Error, "talker: " & Ada.Exceptions.Exception_Message (Error));
      Ada.Command_Line.Set_Exit_Status (1);
end Talker;
