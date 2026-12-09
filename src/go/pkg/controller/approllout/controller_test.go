// Copyright 2019 The Cloud Robotics Authors
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//      http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

package approllout

import (
	"reflect"
	"strings"
	"testing"

	"go.opentelemetry.io/otel"
	sdktrace "go.opentelemetry.io/otel/sdk/trace"
	"go.opentelemetry.io/otel/trace"
	"helm.sh/helm/v3/pkg/chartutil"
	core "k8s.io/api/core/v1"
	metav1 "k8s.io/apimachinery/pkg/apis/meta/v1"
	"k8s.io/apimachinery/pkg/runtime"
	"k8s.io/apimachinery/pkg/types"
	"k8s.io/client-go/util/workqueue"
	kclient "sigs.k8s.io/controller-runtime/pkg/client"
	"sigs.k8s.io/controller-runtime/pkg/client/fake"
	"sigs.k8s.io/controller-runtime/pkg/reconcile"
	"sigs.k8s.io/yaml"

	apps "github.com/googlecloudrobotics/core/src/go/pkg/apis/apps/v1alpha1"
	registry "github.com/googlecloudrobotics/core/src/go/pkg/apis/registry/v1alpha1"
)

func marshalYAML(t *testing.T, v interface{}) string {
	t.Helper()
	b, err := yaml.Marshal(v)
	if err != nil {
		t.Fatal(err)
	}
	return string(b)
}

func unmarshalYAML(t *testing.T, v interface{}, s string) {
	t.Helper()
	if err := yaml.Unmarshal([]byte(strings.TrimSpace(s)), v); err != nil {
		t.Fatal(err)
	}
}

func verifyChartAssignment(t *testing.T, want, got *apps.ChartAssignment) {
	t.Helper()
	// Compare serialized YAML for easier diff detection and to avoid complicated
	// comparisons for map[string]interface{} values.
	wantStr := marshalYAML(t, want)
	gotStr := marshalYAML(t, got)

	if wantStr != gotStr {
		t.Fatalf("expected ChartAssignment: \n%s\ngot:\n%s\n", wantStr, gotStr)
	}
}

func TestMergeValues(t *testing.T) {
	tests := []struct {
		name   string
		layers []map[string]any
		want   chartutil.Values
	}{
		{
			name:   "no layers",
			layers: nil,
			want:   chartutil.Values{},
		},
		{
			name:   "nil and empty layers",
			layers: []map[string]any{nil, {}, nil},
			want:   chartutil.Values{},
		},
		{
			name: "precedence across three layers with nested maps, scalars, and lists",
			layers: []map[string]any{
				{
					"onlyBase": "base",
					"scalar":   "v0",
					"list":     []any{"a", "b"},
					"nested": map[string]any{
						"keepBase": "v0",
						"override": "v0",
						"deep": map[string]any{
							"x": int64(1),
							"y": int64(2),
						},
					},
				},
				nil,
				{
					"scalar": "v1",
					"list":   []any{"c"},
					"nested": map[string]any{
						"override": "v1",
						"keepMid":  true,
						"deep": map[string]any{
							"y": int64(20),
						},
					},
				},
				{
					"scalar": "v2",
					"nested": map[string]any{
						"deep": map[string]any{
							"z": int64(30),
						},
					},
				},
			},
			want: chartutil.Values{
				"onlyBase": "base",
				"scalar":   "v2",
				"list":     []any{"c"},
				"nested": map[string]any{
					"keepBase": "v0",
					"override": "v1",
					"keepMid":  true,
					"deep": map[string]any{
						"x": int64(1),
						"y": int64(20),
						"z": int64(30),
					},
				},
			},
		},
		{
			name: "table overrides scalar and scalar overrides table",
			layers: []map[string]any{
				{
					"toScalar": map[string]any{"a": "1"},
					"toTable":  "scalar",
					"viaScalar": map[string]any{
						"stale": "from-base",
					},
				},
				{
					"toScalar":  "replaced",
					"viaScalar": "middle-scalar",
				},
				{
					"toTable": map[string]any{"b": "2"},
					"viaScalar": map[string]any{
						"fresh": "from-top",
					},
				},
			},
			want: chartutil.Values{
				"toScalar": "replaced",
				"toTable":  map[string]any{"b": "2"},
				"viaScalar": map[string]any{
					"fresh": "from-top",
				},
			},
		},
		{
			name: "nil value nullifies lower layers across three layers",
			layers: []map[string]any{
				{"drop": "v0", "keep": "v0"},
				{"drop": "v1"},
				{"drop": nil},
			},
			want: chartutil.Values{
				"keep": "v0",
			},
		},
	}

	for _, tc := range tests {
		t.Run(tc.name, func(t *testing.T) {
			got := mergeValues(tc.layers...)
			if !reflect.DeepEqual(got, tc.want) {
				t.Errorf("mergeValues() =\n%s\nwant:\n%s", marshalYAML(t, got), marshalYAML(t, tc.want))
			}
		})
	}

	t.Run("does not mutate inputs or alias nested maps", func(t *testing.T) {
		base := map[string]any{
			"drop": "from-base",
			"nested": map[string]any{
				"shared": "original",
				"list":   []any{"a"},
			},
		}
		override := map[string]any{
			"drop": nil,
			"nested": map[string]any{
				"added": "from-override",
			},
		}
		baseSnapshot := runtime.DeepCopyJSON(base)
		overrideSnapshot := runtime.DeepCopyJSON(override)

		got := mergeValues(base, override)

		// Mutate the returned map to ensure no nested maps/slices are shared with inputs.
		gotNested := got["nested"].(map[string]any)
		gotNested["shared"] = "mutated"
		gotNested["added"] = "mutated"
		gotNested["list"].([]any)[0] = "mutated"

		if !reflect.DeepEqual(base, baseSnapshot) {
			t.Errorf("base layer was mutated: got %#v, want %#v", base, baseSnapshot)
		}
		if !reflect.DeepEqual(override, overrideSnapshot) {
			t.Errorf("override layer was mutated: got %#v, want %#v", override, overrideSnapshot)
		}
	})
}

func TestNewRobotChartAssignment(t *testing.T) {
	var app apps.App
	unmarshalYAML(t, &app, `
metadata:
  name: foo
spec:
  repository: https://example.org/helm
  version: 1.2.3
  components:
    robot:
      name: foo-robot
      inline: abcdefgh
	`)

	var rollout apps.AppRollout
	unmarshalYAML(t, &rollout, `
metadata:
  name: foo-rollout
  labels:
    lkey1: lval1
  annotations:
    akey1: aval1
  namespace: default
spec:
  appName: prometheus
  robots:
  - selector:
      any: true
    values:
      foo1: bar1
    version: 1.2.4
 `)

	var robot registry.Robot
	unmarshalYAML(t, &robot, `
metadata:
  name: robot1
	`)

	baseValues := chartutil.Values{
		"foo2": "bar2",
	}

	var expected apps.ChartAssignment
	unmarshalYAML(t, &expected, `
metadata:
  name: foo-rollout-robot-robot1
  labels:
    lkey1: lval1
    cloudrobotics.com/robot-name: robot1
  annotations:
    akey1: aval1
spec:
  clusterName: robot1
  namespaceName: app-foo-rollout
  chart:
    repository: https://example.org/helm
    version: 1.2.4
    name: foo-robot
    inline: abcdefgh
    values:
      robot:
        name: robot1
      foo1: bar1
      foo2: bar2
	`)

	result := newRobotChartAssignment(&robot, &app, &rollout, &rollout.Spec.Robots[0], baseValues)
	verifyChartAssignment(t, &expected, result)
}

func TestNewCloudChartAssignment(t *testing.T) {
	var app apps.App
	unmarshalYAML(t, &app, `
metadata:
  name: foo
spec:
  repository: https://example.org/helm
  version: 1.2.3
  components:
    cloud:
      name: foo-cloud
      inline: abcdefgh
	`)

	var rollout apps.AppRollout
	unmarshalYAML(t, &rollout, `
metadata:
  name: foo-rollout
  labels:
    lkey1: lval1
  annotations:
    akey1: aval1
  namespace: default
spec:
  appName: prometheus
  cloud:
    values:
      robots: should_be_overwritten
      foo1: bar1
 `)

	var robot1, robot2 registry.Robot
	unmarshalYAML(t, &robot1, `
metadata:
  name: robot1
	`)
	unmarshalYAML(t, &robot2, `
metadata:
  name: robot2
	`)

	baseValues := chartutil.Values{
		"foo2": "bar2",
	}

	var expected apps.ChartAssignment
	unmarshalYAML(t, &expected, `
metadata:
  name: foo-rollout-cloud
  labels:
    lkey1: lval1
  annotations:
    akey1: aval1
spec:
  clusterName: cloud
  namespaceName: app-foo-rollout
  chart:
    repository: https://example.org/helm
    version: 1.2.3
    name: foo-cloud
    inline: abcdefgh
    values:
      robots:
      - name: robot1
      - name: robot2
      foo1: bar1
      foo2: bar2
	`)

	result := newCloudChartAssignment(&app, &rollout, baseValues, &robot1, &robot2)
	verifyChartAssignment(t, &expected, result)
}

func TestGenerateChartAssignments(t *testing.T) {
	var app apps.App
	unmarshalYAML(t, &app, `
metadata:
  name: foo
spec:
  components:
    cloud:
      inline: inline-cloud
    robot:
      inline: inline-robot
	`)

	var robots [3]registry.Robot

	unmarshalYAML(t, &robots[0], `
metadata:
  name: robot1
	`)
	unmarshalYAML(t, &robots[1], `
metadata:
  name: robot2
  labels:
    a: b
	`)
	unmarshalYAML(t, &robots[2], `
metadata:
  name: robot3
  labels:
    a: c
	`)

	baseValues := chartutil.Values{
		"foo2": "bar2",
	}

	// Rollout with two selectors that select robot1 and robot3 respectively.
	// robot2 is not matched at all.
	var rollout apps.AppRollout
	unmarshalYAML(t, &rollout, `
metadata:
  name: foo-rollout
  namespace: default
spec:
  appName: foo
  cloud:
    values:
      robots: should_be_overwritten
      foo1: bar1
  robots:
  # robot1
  - selector:
      matchExpressions:
      - {key: a, operator: DoesNotExist}
  # robot3
  - selector:
      matchLabels:
        a: c
    values:
      foo3: bar3
	`)

	var expected [3]apps.ChartAssignment
	unmarshalYAML(t, &expected[0], `
metadata:
  name: foo-rollout-cloud
spec:
  clusterName: cloud
  namespaceName: app-foo-rollout
  chart:
    inline: inline-cloud
    values:
      foo1: bar1
      foo2: bar2
      robots:
      - name: robot1
      - name: robot3
	`)
	unmarshalYAML(t, &expected[1], `
metadata:
  name: foo-rollout-robot-robot1
  labels:
    cloudrobotics.com/robot-name: robot1
spec:
  clusterName: robot1
  namespaceName: app-foo-rollout
  chart:
    inline: inline-robot
    values:
      robot:
        name: robot1
      foo2: bar2
      `)
	unmarshalYAML(t, &expected[2], `
metadata:
  name: foo-rollout-robot-robot3
  labels:
    cloudrobotics.com/robot-name: robot3
spec:
  clusterName: robot3
  namespaceName: app-foo-rollout
  chart:
    inline: inline-robot
    values:
      robot:
        name: robot3
      foo2: bar2
      foo3: bar3
      `)

	al := []apps.App{app}
	cas, err := generateChartAssignments(al, robots[:], &rollout, baseValues)
	if err != nil {
		t.Fatalf("Generate failed: %s", err)
	}
	if len(cas) != len(expected) {
		t.Errorf("Expected %d ChartAssignments, got %d", len(expected), len(cas))
	}
	for i, ca := range cas {
		verifyChartAssignment(t, &expected[i], ca)
	}
}

// generateApp will generate an app for testing
func generateApp(name, version, robotPayload, cloudPayload string) apps.App {
	return apps.App{
		ObjectMeta: metav1.ObjectMeta{
			Name: name,
			Labels: map[string]string{
				labelAppName:    name,
				labelAppVersion: version,
			},
		},
		Spec: apps.AppSpec{
			Components: apps.AppComponents{
				Cloud: apps.AppComponent{
					Name:   "cloud",
					Inline: cloudPayload,
				},
				Robot: apps.AppComponent{
					Name:   "robot",
					Inline: robotPayload,
				},
			},
		},
	}
}

// generateRobot will generate a robot named |name| with the labels
func generateRobot(name string, labels map[string]string) registry.Robot {
	return registry.Robot{
		ObjectMeta: metav1.ObjectMeta{
			Name:   name,
			Labels: labels,
		},
	}
}

// generateRollout will create a rollout pointing at AppName
func generateRollout(name, appName string) apps.AppRollout {
	return apps.AppRollout{
		ObjectMeta: metav1.ObjectMeta{
			Name: name,
		},
		Spec: apps.AppRolloutSpec{
			AppName: appName,
		},
	}
}

// addRobotToRollout will add a robot component with the match label & version.
func addRobotToRollout(ar *apps.AppRollout, matchLabel, matchValue, version string) {
	ar.Spec.Robots = append(ar.Spec.Robots, apps.AppRolloutSpecRobot{
		Version: version,
		Selector: &apps.RobotSelector{
			LabelSelector: &metav1.LabelSelector{
				MatchLabels: map[string]string{
					matchLabel: matchValue,
				},
			},
		},
	})
}

// The tests below deal with vApp, this is a short form for versioned App

// TestGenerateChartAssignments_vApps tests rollout with versioned Apps
func TestGenerateChartAssignments_vApps(t *testing.T) {
	appName := "myapp"
	appVersion := "17"
	testLabel := "test-label"
	testValueA := "test-value"
	testValueB := "test-value-2"
	al := []apps.App{
		generateApp(appName, "", "testpayload", ""),
		generateApp(appName, appVersion, "testpayload", ""),
	}
	robots := []registry.Robot{
		generateRobot("robot1", map[string]string{
			testLabel: testValueA,
		}),
		generateRobot("robot2", map[string]string{
			testLabel: testValueA,
		}),
		generateRobot("robot3", map[string]string{
			testLabel: testValueB,
		}),
	}
	rollout := generateRollout("test", appName)
	// a versioned app matching robots testValueA
	addRobotToRollout(&rollout, testLabel, testValueA, appVersion)
	// the canonical app matching robots testValueB
	addRobotToRollout(&rollout, testLabel, testValueB, "")
	// Simply test that this works, and does not throw errors.
	_, err := generateChartAssignments(al, robots[:], &rollout, nil)
	if err != nil {
		t.Fatalf("Generate failed: %v", err)
	}
}

// TestGenerateChartAssignments_vAppMissing tests a missing App version
func TestGenerateChartAssignments_vAppMissing(t *testing.T) {
	appName := "myapp"
	appVersion := "17"
	newAppVersion := "18"
	testLabel := "test-label"
	testValueA := "test-value"
	al := []apps.App{
		generateApp(appName, appVersion, "testpayload", ""),
	}
	robots := []registry.Robot{
		generateRobot("robot1", map[string]string{
			testLabel: testValueA,
		}),
	}
	rollout := generateRollout("test", appName)
	// a versioned app matching robots testValueA
	addRobotToRollout(&rollout, testLabel, testValueA, newAppVersion)
	// Simply test that this works, and does throw an error.
	_, err := generateChartAssignments(al, robots[:], &rollout, nil)
	if err == nil {
		t.Fatal("Requesting a non-existant app should fail, but didn't")
	}
}

// TestGenerateChartAssignments_vAppCloud tests a cloud cas
func TestGenerateChartAssignments_vAppCloud(t *testing.T) {
	appName := "myapp"
	appVersion := "17"
	testLabel := "test-label"
	testValueA := "test-value"
	al := []apps.App{
		// Cloud does not have a Version field, and thus requires this
		// non versioned, canonical app.
		generateApp(appName, "", "testpayload", "cloudpayload"),
		generateApp(appName, appVersion, "testpayload", ""),
	}
	robots := []registry.Robot{
		generateRobot("robot1", map[string]string{
			testLabel: testValueA,
		}),
	}
	rollout := generateRollout("test", appName)
	// a versioned app matching robots testValueA
	addRobotToRollout(&rollout, testLabel, testValueA, appVersion)
	// expand to cover cloud
	rollout.Spec.Cloud = apps.AppRolloutSpecCloud{}
	// Simply test that this works, and does throw an error.
	cas, err := generateChartAssignments(al, robots[:], &rollout, nil)
	if err != nil {
		t.Fatal("generate chart assignment with cloud rollout")
	}
	if len(cas) != 2 {
		t.Fatalf("chart assingments, expected 2, got %d", len(cas))
	}
}

// TestGenerateChartAssignments_vAppCloudMissing tests cloud rollout w/out App
//
// As the Cloud field is not versioned, it needs the canonical version of the
// app to exist. In this test, we only create versioned Apps, and thus
// the generation will fail.
func TestGenerateChartAssignments_vAppCloudMissing(t *testing.T) {
	appName := "myapp"
	appVersion := "17"
	al := []apps.App{
		// only the versioned App will exist.
		generateApp(appName, appVersion, "testpayload", "cloudpayload"),
	}
	rollout := generateRollout("test", appName)
	// expand to cover cloud
	rollout.Spec.Cloud = apps.AppRolloutSpecCloud{}
	// Simply test that this works, and does throw an error.
	_, err := generateChartAssignments(al, nil, &rollout, nil)
	if err != nil {
		t.Fatal("cloud rollout without unversioned app should pass, if rollout has no Cloud Values in Spec.")
	}
	rollout.Spec.Cloud = apps.AppRolloutSpecCloud{Values: apps.ConfigValues{
		"test": 1,
	}}
	// Simply test that this works, and does throw an error.
	_, err = generateChartAssignments(al, nil, &rollout, nil)
	if err != nil {
		t.Fatal("cloud rollout without unversioned app should pass, (and log) if rollout has Cloud Values in Spec.")
	}
}

func TestGenerateChartAssignments_cloudPerRobot(t *testing.T) {
	var app apps.App
	unmarshalYAML(t, &app, `
metadata:
  name: foo
spec:
  components:
    cloud:
      inline: inline-cloud
	`)

	var robots [2]registry.Robot

	unmarshalYAML(t, &robots[0], `
metadata:
  name: robot1
	`)
	unmarshalYAML(t, &robots[1], `
metadata:
  name: robot2
  labels:
    a: b
	`)

	// Rollout selects robot1, but not robot2.
	var rollout apps.AppRollout
	unmarshalYAML(t, &rollout, `
metadata:
  name: foo-rollout
  namespace: default
spec:
  appName: foo
  cloud:
    values:
      robots: should_be_overwritten
  robots:
  # robot1
  - selector:
      matchExpressions:
      - {key: a, operator: DoesNotExist}
	`)

	var expected apps.ChartAssignment
	unmarshalYAML(t, &expected, `
metadata:
  name: foo-rollout-cloud
spec:
  clusterName: cloud
  namespaceName: app-foo-rollout
  chart:
    inline: inline-cloud
    values:
      robots:
      - name: robot1
	`)

	al := []apps.App{app}
	cas, err := generateChartAssignments(al, robots[:], &rollout, nil)
	if err != nil {
		t.Fatalf("Generate failed: %s", err)
	}
	if len(cas) != 1 {
		t.Fatalf("Expected 1 ChartAssignments, got %d", len(cas))
	}
	verifyChartAssignment(t, &expected, cas[0])
}

func TestGenerateChartAssignments_selectorOverlap(t *testing.T) {
	var app apps.App
	unmarshalYAML(t, &app, `
metadata:
  name: foo
spec:
  components:
    robot:
      inline: inline-robot
	`)

	var robots [2]registry.Robot
	unmarshalYAML(t, &robots[0], `
metadata:
  name: robot1
	`)
	unmarshalYAML(t, &robots[1], `
metadata:
  name: robot2
  labels:
    a: b
	`)

	// Rollout with two selectors that match the same robot.
	var rollout apps.AppRollout
	unmarshalYAML(t, &rollout, `
metadata:
  name: foo-rollout
spec:
  appName: foo
  robots:
  - selector:
      any: true
  - selector:
      matchLabels:
        a: b
	`)
	al := []apps.App{app}
	_, err := generateChartAssignments(al, robots[:], &rollout, nil)
	if exp := errRobotSelectorOverlap("robot2"); err != exp {
		t.Fatalf("expected error %q but got %q", exp, err)
	}
}

func TestSetStatus(t *testing.T) {
	var ca1, ca2, ca3 apps.ChartAssignment
	unmarshalYAML(t, &ca1, `
metadata:
  name: ca1
status:
  phase: Failed
	`)
	unmarshalYAML(t, &ca2, `
metadata:
  name: ca2
status:
  phase: Settled
	`)
	unmarshalYAML(t, &ca3, `
metadata:
  name: ca3
status:
  phase: Ready
	`)

	var ar apps.AppRollout
	setStatus(&ar, 100, []apps.ChartAssignment{ca1, ca2, ca3})

	if ar.Status.Assignments != 100 {
		t.Errorf("Expected .status.assignments to be %d but got %d", 100, ar.Status.Assignments)
	}
	if ar.Status.FailedAssignments != 1 {
		t.Errorf("Expected .status.failedAssignments to be %d but got %d", 1, ar.Status.FailedAssignments)
	}
	if ar.Status.SettledAssignments != 2 {
		t.Errorf("Expected .status.settledAssignments to be %d but got %d", 2, ar.Status.SettledAssignments)
	}
	if ar.Status.ReadyAssignments != 1 {
		t.Errorf("Expected .status.readyAssignments to be %d but got %d", 1, ar.Status.ReadyAssignments)
	}
	if c := ar.Status.Conditions[0]; c.Type != apps.AppRolloutConditionSettled ||
		c.Status != core.ConditionFalse {
		t.Errorf("Unexpected first condition %v, expected Settled=False", c)
	}
	if c := ar.Status.Conditions[1]; c.Type != apps.AppRolloutConditionReady ||
		c.Status != core.ConditionFalse {
		t.Errorf("Unexpected second condition %v, expected Ready=False", c)
	}
}

func TestReconciler_Reconcile(t *testing.T) {
	scheme := runtime.NewScheme()
	apps.AddToScheme(scheme)
	registry.AddToScheme(scheme)
	core.AddToScheme(scheme)

	tests := []struct {
		name       string
		ar         *apps.AppRollout
		app        *apps.App
		robot      *registry.Robot
		reqName    string
		wantResult reconcile.Result
		wantErr    bool
		verify     func(t *testing.T, client kclient.Client)
	}{
		{
			name:    "Success",
			reqName: "my-rollout",
			ar: &apps.AppRollout{
				ObjectMeta: metav1.ObjectMeta{
					Name:       "my-rollout",
					UID:        "rollout-uid",
					Generation: 1,
				},
				Spec: apps.AppRolloutSpec{
					AppName: "my-app",
					Robots: []apps.AppRolloutSpecRobot{
						{
							Selector: &apps.RobotSelector{
								Any: new(true),
							},
						},
					},
				},
			},
			app: &apps.App{
				ObjectMeta: metav1.ObjectMeta{
					Name: "my-app",
					Labels: map[string]string{
						labelAppName: "my-app",
					},
				},
				Spec: apps.AppSpec{
					Components: apps.AppComponents{
						Cloud: apps.AppComponent{
							Inline: "cloud-manifests",
						},
						Robot: apps.AppComponent{
							Inline: "robot-manifests",
						},
					},
				},
			},
			robot: &registry.Robot{
				ObjectMeta: metav1.ObjectMeta{
					Name: "my-robot",
				},
			},
			wantResult: reconcile.Result{},
			verify: func(t *testing.T, client kclient.Client) {
				var cloudCA apps.ChartAssignment
				err := client.Get(t.Context(), kclient.ObjectKey{Name: "my-rollout-cloud"}, &cloudCA)
				if err != nil {
					t.Fatalf("Failed to get cloud CA: %v", err)
				}
				if cloudCA.Spec.ClusterName != "cloud" {
					t.Errorf("Expected clusterName 'cloud', got %q", cloudCA.Spec.ClusterName)
				}

				var robotCA apps.ChartAssignment
				err = client.Get(t.Context(), kclient.ObjectKey{Name: "my-rollout-robot-my-robot"}, &robotCA)
				if err != nil {
					t.Fatalf("Failed to get robot CA: %v", err)
				}
				if robotCA.Spec.ClusterName != "my-robot" {
					t.Errorf("Expected clusterName 'my-robot', got %q", robotCA.Spec.ClusterName)
				}

				var updatedAr apps.AppRollout
				err = client.Get(t.Context(), kclient.ObjectKey{Name: "my-rollout"}, &updatedAr)
				if err != nil {
					t.Fatalf("Failed to get AppRollout: %v", err)
				}
				if updatedAr.Status.Assignments != 2 {
					t.Errorf("Expected 2 assignments in status, got %d", updatedAr.Status.Assignments)
				}
			},
		},
		{
			name:    "SelectorOverlap",
			reqName: "my-rollout",
			ar: &apps.AppRollout{
				ObjectMeta: metav1.ObjectMeta{
					Name:       "my-rollout",
					UID:        "rollout-uid",
					Generation: 1,
				},
				Spec: apps.AppRolloutSpec{
					AppName: "my-app",
					Robots: []apps.AppRolloutSpecRobot{
						{
							Selector: &apps.RobotSelector{
								Any: new(true),
							},
						},
						{
							Selector: &apps.RobotSelector{
								Any: new(true),
							},
						},
					},
				},
			},
			app: &apps.App{
				ObjectMeta: metav1.ObjectMeta{
					Name: "my-app",
					Labels: map[string]string{
						labelAppName: "my-app",
					},
				},
				Spec: apps.AppSpec{
					Components: apps.AppComponents{
						Robot: apps.AppComponent{
							Inline: "robot-manifests",
						},
					},
				},
			},
			robot: &registry.Robot{
				ObjectMeta: metav1.ObjectMeta{
					Name: "my-robot",
				},
			},
			wantResult: reconcile.Result{},
			verify: func(t *testing.T, client kclient.Client) {
				var updatedAr apps.AppRollout
				err := client.Get(t.Context(), kclient.ObjectKey{Name: "my-rollout"}, &updatedAr)
				if err != nil {
					t.Fatalf("Failed to get AppRollout: %v", err)
				}

				var settledCond *apps.AppRolloutCondition
				for _, c := range updatedAr.Status.Conditions {
					if c.Type == apps.AppRolloutConditionSettled {
						settledCond = &c
						break
					}
				}
				if settledCond == nil {
					t.Fatal("Settled condition not found")
				}
				if settledCond.Status != core.ConditionFalse {
					t.Errorf("Expected Settled condition status False, got %v", settledCond.Status)
				}
				if !strings.Contains(settledCond.Message, "was selected multiple times") {
					t.Errorf("Unexpected condition message: %q", settledCond.Message)
				}
			},
		},
	}

	for _, tc := range tests {
		t.Run(tc.name, func(t *testing.T) {
			var initObjs []kclient.Object
			if tc.ar != nil {
				initObjs = append(initObjs, tc.ar)
			}
			if tc.app != nil {
				initObjs = append(initObjs, tc.app)
			}
			if tc.robot != nil {
				initObjs = append(initObjs, tc.robot)
			}

			client := fake.NewClientBuilder().
				WithScheme(scheme).
				WithStatusSubresource(&apps.AppRollout{}).
				WithIndex(&apps.ChartAssignment{}, fieldIndexOwners, indexOwnerReferences).
				WithObjects(initObjs...).
				Build()

			r := &Reconciler{
				kube:       client,
				baseValues: chartutil.Values{},
			}

			req := reconcile.Request{
				NamespacedName: types.NamespacedName{Name: tc.reqName},
			}

			res, err := r.Reconcile(t.Context(), req)
			if (err != nil) != tc.wantErr {
				t.Fatalf("Reconcile() error = %v, wantErr %v", err, tc.wantErr)
			}
			if res != tc.wantResult {
				t.Errorf("Reconcile() res = %v, want %v", res, tc.wantResult)
			}

			if tc.verify != nil {
				tc.verify(t, client)
			}
		})
	}
}

func TestReconciler_EnqueueHelpers(t *testing.T) {
	scheme := runtime.NewScheme()
	apps.AddToScheme(scheme)

	ar := &apps.AppRollout{
		ObjectMeta: metav1.ObjectMeta{
			Name: "my-rollout",
		},
		Spec: apps.AppRolloutSpec{
			AppName: "my-app",
		},
	}

	client := fake.NewClientBuilder().
		WithScheme(scheme).
		WithIndex(&apps.AppRollout{}, fieldIndexAppName, indexAppName).
		WithObjects(ar).
		Build()

	r := &Reconciler{
		kube: client,
	}

	// 1. Test enqueueForApp
	q := workqueue.NewTypedRateLimitingQueue(workqueue.DefaultTypedControllerRateLimiter[reconcile.Request]())
	appObj := &apps.App{
		ObjectMeta: metav1.ObjectMeta{
			Name: "my-app",
		},
	}
	r.enqueueForApp(t.Context(), appObj, q)

	if q.Len() != 1 {
		t.Errorf("Expected 1 item in queue, got %d", q.Len())
	}
	req, _ := q.Get()
	if req.Name != "my-rollout" {
		t.Errorf("Expected enqueued rollout 'my-rollout', got %q", req.Name)
	}
	q.Done(req)

	// 2. Test enqueueForOwner
	q2 := workqueue.NewTypedRateLimitingQueue(workqueue.DefaultTypedControllerRateLimiter[reconcile.Request]())
	ca := &apps.ChartAssignment{
		ObjectMeta: metav1.ObjectMeta{
			Name: "my-ca",
			OwnerReferences: []metav1.OwnerReference{
				{
					APIVersion: "apps.cloudrobotics.com/v1alpha1",
					Kind:       "AppRollout",
					Name:       "owner-rollout",
					UID:        "owner-uid",
					Controller: new(true),
				},
			},
		},
	}
	r.enqueueForOwner(ca, q2)

	if q2.Len() != 1 {
		t.Errorf("Expected 1 item in queue, got %d", q2.Len())
	}
	req2, _ := q2.Get()
	if req2.Name != "owner-rollout" {
		t.Errorf("Expected enqueued rollout 'owner-rollout', got %q", req2.Name)
	}
	q2.Done(req2)
}

func TestReconciler_TracePropagation(t *testing.T) {
	prevTP := otel.GetTracerProvider()
	tp := sdktrace.NewTracerProvider(sdktrace.WithSampler(sdktrace.AlwaysSample()))
	otel.SetTracerProvider(tp)
	t.Cleanup(func() {
		_ = tp.Shutdown(t.Context())
		otel.SetTracerProvider(prevTP)
	})

	scheme := runtime.NewScheme()
	apps.AddToScheme(scheme)
	registry.AddToScheme(scheme)
	core.AddToScheme(scheme)

	ar := &apps.AppRollout{
		ObjectMeta: metav1.ObjectMeta{
			Name:       "my-rollout",
			UID:        "rollout-uid",
			Generation: 1,
			Annotations: map[string]string{
				"traceparent": "00-4bf92f3577b34da6a3ce929d0e0e4736-00f067aa0ba902b7-01",
			},
		},
		Spec: apps.AppRolloutSpec{
			AppName: "my-app",
		},
	}
	app := &apps.App{
		ObjectMeta: metav1.ObjectMeta{
			Name: "my-app",
			Labels: map[string]string{
				labelAppName: "my-app",
			},
		},
		Spec: apps.AppSpec{
			Components: apps.AppComponents{
				Cloud: apps.AppComponent{
					Inline: "cloud-manifests",
				},
			},
		},
	}

	client := fake.NewClientBuilder().
		WithScheme(scheme).
		WithStatusSubresource(&apps.AppRollout{}).
		WithIndex(&apps.ChartAssignment{}, fieldIndexOwners, indexOwnerReferences).
		WithObjects(ar, app).
		Build()

	r := &Reconciler{
		kube:       client,
		baseValues: chartutil.Values{},
	}

	req := reconcile.Request{
		NamespacedName: types.NamespacedName{Name: "my-rollout"},
	}

	if _, err := r.Reconcile(t.Context(), req); err != nil {
		t.Fatalf("First Reconcile() error = %v", err)
	}

	var cloudCA apps.ChartAssignment
	if err := client.Get(t.Context(), kclient.ObjectKey{Name: "my-rollout-cloud"}, &cloudCA); err != nil {
		t.Fatalf("Failed to get cloud CA: %v", err)
	}
	firstTraceparent := cloudCA.Annotations["traceparent"]
	if !strings.HasPrefix(firstTraceparent, "00-4bf92f3577b34da6a3ce929d0e0e4736-") {
		t.Errorf("Expected traceparent with inherited trace ID, got %q", firstTraceparent)
	}
	if firstTraceparent == "00-4bf92f3577b34da6a3ce929d0e0e4736-00f067aa0ba902b7-01" {
		t.Errorf("Expected child span ID in traceparent, got unchanged parent %q", firstTraceparent)
	}
	if _, ok := cloudCA.Annotations["cloudrobotics.com/trace-id"]; ok {
		t.Errorf("Expected deprecated cloudrobotics.com/trace-id not to be set, got %q", cloudCA.Annotations["cloudrobotics.com/trace-id"])
	}
	firstRV := cloudCA.ResourceVersion

	// Clear rollout annotations and reconcile again; trace annotations alone must not trigger an update.
	if err := client.Get(t.Context(), kclient.ObjectKey{Name: "my-rollout"}, ar); err != nil {
		t.Fatalf("Failed to get AppRollout: %v", err)
	}
	ar.Annotations = nil
	if err := client.Update(t.Context(), ar); err != nil {
		t.Fatalf("Failed to update AppRollout: %v", err)
	}

	if _, err := r.Reconcile(t.Context(), req); err != nil {
		t.Fatalf("Second Reconcile() error = %v", err)
	}
	if err := client.Get(t.Context(), kclient.ObjectKey{Name: "my-rollout-cloud"}, &cloudCA); err != nil {
		t.Fatalf("Failed to get cloud CA: %v", err)
	}
	if cloudCA.ResourceVersion != firstRV {
		t.Errorf("Expected ChartAssignment ResourceVersion %q to be unchanged on no-op reconcile, got %q", firstRV, cloudCA.ResourceVersion)
	}
}

func TestExtractParentSpanContext_LegacyTraceID(t *testing.T) {
	ar := &apps.AppRollout{
		ObjectMeta: metav1.ObjectMeta{
			Name: "legacy-rollout",
			Annotations: map[string]string{
				"cloudrobotics.com/trace-id": "4bf92f3577b34da6a3ce929d0e0e4736",
			},
		},
	}
	ctx := extractParentSpanContext(t.Context(), ar)
	sc := trace.SpanContextFromContext(ctx)
	if !sc.IsValid() {
		t.Fatalf("Expected valid SpanContext from legacy cloudrobotics.com/trace-id, got invalid: %+v", sc)
	}
	if !sc.IsRemote() {
		t.Errorf("Expected remote SpanContext")
	}
	if !sc.IsSampled() {
		t.Errorf("Expected sampled SpanContext")
	}
	if got := sc.TraceID().String(); got != "4bf92f3577b34da6a3ce929d0e0e4736" {
		t.Errorf("Expected TraceID = 4bf92f3577b34da6a3ce929d0e0e4736, got %q", got)
	}
}

func TestGenerateChartAssignments_MixedRemoteAndInline(t *testing.T) {
	tests := []struct {
		name      string
		cloudComp apps.AppComponent
		robotComp apps.AppComponent
		wantCloud apps.AssignedChart
		wantRobot apps.AssignedChart
	}{
		{
			name:      "cloud remote, robot inline",
			cloudComp: apps.AppComponent{Name: "my-app-cloud"},
			robotComp: apps.AppComponent{Inline: "robot-tgz-b64"},
			wantCloud: apps.AssignedChart{
				Repository: "oci://example.com/charts",
				Version:    "1.2.3",
				Name:       "my-app-cloud",
			},
			wantRobot: apps.AssignedChart{
				Inline: "robot-tgz-b64",
			},
		},
		{
			name:      "cloud inline, robot remote",
			cloudComp: apps.AppComponent{Inline: "cloud-tgz-b64"},
			robotComp: apps.AppComponent{Name: "my-app-robot"},
			wantCloud: apps.AssignedChart{
				Inline: "cloud-tgz-b64",
			},
			wantRobot: apps.AssignedChart{
				Repository: "oci://example.com/charts",
				Version:    "1.2.3",
				Name:       "my-app-robot",
			},
		},
	}

	for _, tc := range tests {
		t.Run(tc.name, func(t *testing.T) {
			app := apps.App{
				ObjectMeta: metav1.ObjectMeta{
					Name: "my-app",
					Labels: map[string]string{
						labelAppName:    "my-app",
						labelAppVersion: "",
					},
				},
				Spec: apps.AppSpec{
					Repository: "oci://example.com/charts",
					Version:    "1.2.3",
					Components: apps.AppComponents{
						Cloud: tc.cloudComp,
						Robot: tc.robotComp,
					},
				},
			}
			robots := []registry.Robot{generateRobot("robot-1", nil)}
			rollout := &apps.AppRollout{
				ObjectMeta: metav1.ObjectMeta{Name: "my-rollout"},
				Spec: apps.AppRolloutSpec{
					AppName: "my-app",
					Robots: []apps.AppRolloutSpecRobot{
						{Selector: &apps.RobotSelector{Any: new(true)}},
					},
				},
			}

			cas, err := generateChartAssignments([]apps.App{app}, robots, rollout, chartutil.Values{})
			if err != nil {
				t.Fatalf("generateChartAssignments() error = %v", err)
			}
			if len(cas) != 2 {
				t.Fatalf("Expected 2 ChartAssignments, got %d", len(cas))
			}

			byName := map[string]*apps.ChartAssignment{}
			for _, ca := range cas {
				byName[ca.Name] = ca
			}

			cloudCA := byName["my-rollout-cloud"]
			if cloudCA == nil {
				t.Fatalf("Missing cloud ChartAssignment")
			}
			gotCloud := cloudCA.Spec.Chart
			gotCloud.Values = nil
			if !reflect.DeepEqual(gotCloud, tc.wantCloud) {
				t.Errorf("Cloud chart = %+v, want %+v", gotCloud, tc.wantCloud)
			}

			robotCA := byName["my-rollout-robot-robot-1"]
			if robotCA == nil {
				t.Fatalf("Missing robot ChartAssignment")
			}
			gotRobot := robotCA.Spec.Chart
			gotRobot.Values = nil
			if !reflect.DeepEqual(gotRobot, tc.wantRobot) {
				t.Errorf("Robot chart = %+v, want %+v", gotRobot, tc.wantRobot)
			}
		})
	}
}
