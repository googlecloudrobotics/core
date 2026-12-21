// Copyright 2022 The Cloud Robotics Authors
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

package k8s

import (
	"context"
	"errors"
	"testing"
	"time"

	corev1 "k8s.io/api/core/v1"
	kerrors "k8s.io/apimachinery/pkg/api/errors"
	metav1 "k8s.io/apimachinery/pkg/apis/meta/v1"
	"k8s.io/apimachinery/pkg/types"
	"k8s.io/apimachinery/pkg/util/wait"
	"k8s.io/client-go/kubernetes/fake"

	"github.com/googlecloudrobotics/core/src/go/cmd/token-vendor/repository"
	registryv1alpha1 "github.com/googlecloudrobotics/core/src/go/pkg/apis/registry/v1alpha1"
	crfake "github.com/googlecloudrobotics/core/src/go/pkg/client/versioned/fake"
)

// Publish a key, retrieve it again and check listing of all keys.
func TestPublishListLookup(t *testing.T) {
	ctx := t.Context()
	cs := fake.NewSimpleClientset()
	kcl, err := NewK8sRepository(ctx, cs, crfake.NewSimpleClientset(), "default", "")
	if err != nil {
		t.Fatal(err)
	}
	const id = "testdevice"
	const key = "testkey"
	if err = kcl.PublishKey(ctx, id, key, repository.PublishOptions{}); err != nil {
		t.Fatal(err)
	}
	if _, err = kcl.LookupKey(ctx, id); err != nil {
		t.Fatal(err)
	}
	devices, err := kcl.ListAllDeviceIDs(ctx)
	if err != nil {
		t.Fatal(err)
	}
	if len(devices) != 1 || devices[0] != id {
		t.Fatalf(`ListAllDeviceIDs() = %v, want [%q]`, devices, id)
	}
}

// Publish a key and override it with another one.
func TestPublishKeyUpdate(t *testing.T) {
	ctx := t.Context()
	cs := fake.NewSimpleClientset()
	kcl, err := NewK8sRepository(ctx, cs, crfake.NewSimpleClientset(), "default", "")
	if err != nil {
		t.Fatal(err)
	}
	const id = "testdevice"
	const key2 = "testkey2"
	if err = kcl.PublishKey(ctx, id, "testkey", repository.PublishOptions{}); err != nil {
		t.Fatal(err)
	}
	if err = kcl.PublishKey(ctx, id, key2, repository.PublishOptions{}); err != nil {
		t.Fatal(err)
	}
	k, err := kcl.LookupKey(ctx, id)
	if err != nil {
		t.Fatal(err)
	}
	if k.PublicKey != key2 {
		t.Fatalf("LookupKey(..) = %q, want %q", k.PublicKey, key2)
	}
}

func TestLookupDoesNotExist(t *testing.T) {
	ctx := t.Context()
	cs := fake.NewSimpleClientset()
	kcl, err := NewK8sRepository(ctx, cs, crfake.NewSimpleClientset(), "default", "")
	if err != nil {
		t.Fatal(err)
	}
	k, err := kcl.LookupKey(ctx, "testdevice")
	if !errors.Is(err, repository.ErrNotFound) {
		t.Fatalf("LookupKey produced wrong error: got %v, want %v", err, repository.ErrNotFound)
	}
	if k != nil {
		t.Fatalf("LookupKey(..) = %q, want nil", k)
	}
}

func TestConfigure(t *testing.T) {
	ctx := t.Context()
	cs := fake.NewSimpleClientset()
	kcl, err := NewK8sRepository(ctx, cs, crfake.NewSimpleClientset(), "default", "")
	if err != nil {
		t.Fatal(err)
	}
	const id = "testdevice"
	const key = "testkey"
	if err = kcl.PublishKey(ctx, id, key, repository.PublishOptions{}); err != nil {
		t.Fatal(err)
	}
	opts := repository.KeyOptions{"svc@example.com", ""}
	if err := kcl.ConfigureKey(ctx, id, opts); err != nil {
		t.Fatal(err)
	}
	k, err := kcl.LookupKey(ctx, id)
	if err != nil {
		t.Fatal(err)
	}
	if k.SAName != "svc@example.com" {
		t.Fatalf("LookupKey: got %q, expected %q", k.SAName, "svc@example.com")
	}
}

func TestReConfigure(t *testing.T) {
	ctx := t.Context()
	cs := fake.NewSimpleClientset()
	kcl, err := NewK8sRepository(ctx, cs, crfake.NewSimpleClientset(), "default", "")
	if err != nil {
		t.Fatal(err)
	}
	const id = "testdevice"
	const key = "testkey"
	if err = kcl.PublishKey(ctx, id, key, repository.PublishOptions{}); err != nil {
		t.Fatal(err)
	}
	opts := repository.KeyOptions{"svc@example.com", ""}
	if err := kcl.ConfigureKey(ctx, id, opts); err != nil {
		t.Fatal(err)
	}
	// remove the config again
	opts = repository.KeyOptions{"", ""}
	if err := kcl.ConfigureKey(ctx, id, opts); err != nil {
		t.Fatal(err)
	}
	k, err := kcl.LookupKey(ctx, id)
	if err != nil {
		t.Fatal(err)
	}
	if k.SAName != "" {
		t.Fatalf("LookupKey: got %q, expected %q", k.SAName, "svc@example.com")
	}
}

func TestPublishKeySetsOwnerReferenceForMatchingRobotCR(t *testing.T) {
	ctx := t.Context()
	cs := fake.NewSimpleClientset()
	robot := &registryv1alpha1.Robot{
		ObjectMeta: metav1.ObjectMeta{
			Name:      "foo",
			Namespace: "default",
			UID:       types.UID("robot-foo-uid"),
		},
	}
	crcs := crfake.NewSimpleClientset(robot)
	kcl, err := NewK8sRepository(ctx, cs, crcs, "default", "")
	if err != nil {
		t.Fatal(err)
	}

	const matchedDeviceID = "robot-foo"
	const unmatchedDeviceID = "robot-unmatched"

	if err := kcl.PublishKey(ctx, matchedDeviceID, "testkey-foo", repository.PublishOptions{}); err != nil {
		t.Fatal(err)
	}
	if err := kcl.PublishKey(ctx, unmatchedDeviceID, "testkey-unmatched", repository.PublishOptions{}); err != nil {
		t.Fatal(err)
	}

	cm, err := cs.CoreV1().ConfigMaps("default").Get(ctx, matchedDeviceID, metav1.GetOptions{})
	if err != nil {
		t.Fatal(err)
	}
	if len(cm.OwnerReferences) != 1 {
		t.Fatalf("matched ConfigMap OwnerReferences = %v, want 1 entry", cm.OwnerReferences)
	}
	if got := cm.OwnerReferences[0]; got.Name != "foo" || got.UID != "robot-foo-uid" || got.Kind != "Robot" {
		t.Fatalf("matched ConfigMap OwnerReference = %+v, want Name=foo UID=robot-foo-uid Kind=Robot", got)
	}

	unmatchedCM, err := cs.CoreV1().ConfigMaps("default").Get(ctx, unmatchedDeviceID, metav1.GetOptions{})
	if err != nil {
		t.Fatal(err)
	}
	if len(unmatchedCM.OwnerReferences) != 0 {
		t.Fatalf("unmatched ConfigMap OwnerReferences = %v, want empty", unmatchedCM.OwnerReferences)
	}
}

func TestRobotCRCreatedAfterPublishKeySetsOwnerReference(t *testing.T) {
	ctx := t.Context()
	cs := fake.NewSimpleClientset()
	crcs := crfake.NewSimpleClientset()
	kcl, err := NewK8sRepository(ctx, cs, crcs, "default", "")
	if err != nil {
		t.Fatal(err)
	}

	const deviceID = "robot-bar"
	if err := kcl.PublishKey(ctx, deviceID, "testkey-bar", repository.PublishOptions{}); err != nil {
		t.Fatal(err)
	}

	robot := &registryv1alpha1.Robot{
		ObjectMeta: metav1.ObjectMeta{
			Name:      "bar",
			Namespace: "default",
			UID:       types.UID("robot-bar-uid"),
		},
	}
	if _, err := crcs.RegistryV1alpha1().Robots("default").Create(ctx, robot, metav1.CreateOptions{}); err != nil {
		t.Fatal(err)
	}

	err = wait.PollUntilContextTimeout(ctx, time.Millisecond, 5*time.Second, true, func(ctx context.Context) (bool, error) {
		cm, err := cs.CoreV1().ConfigMaps("default").Get(ctx, deviceID, metav1.GetOptions{})
		if err != nil {
			return false, err
		}
		return len(cm.OwnerReferences) == 1 && cm.OwnerReferences[0].UID == "robot-bar-uid", nil
	})
	if err != nil {
		t.Fatalf("expected ConfigMap %q to receive OwnerReference after Robot CR creation: %v", deviceID, err)
	}
}

// A key can be owned by a Robot CR that doesn't match its device ID. For
// example, a user might set up a new device as lab-pc-01, but the device
// authenticates as robot-node-1234 until its configuration tells it that name.
func TestPublishKeyWithRobotNameSetsOwnerReference(t *testing.T) {
	ctx := t.Context()
	cs := fake.NewSimpleClientset()
	crcs := crfake.NewSimpleClientset(
		// Matches the device ID, but mustn't own the key, as robot-name takes
		// precedence.
		&registryv1alpha1.Robot{
			ObjectMeta: metav1.ObjectMeta{
				Name:      "node-1234",
				Namespace: "default",
				UID:       types.UID("node-1234-uid"),
			},
		},
		&registryv1alpha1.Robot{
			ObjectMeta: metav1.ObjectMeta{
				Name:      "my-cluster",
				Namespace: "default",
				UID:       types.UID("my-cluster-uid"),
			},
		},
	)
	kcl, err := NewK8sRepository(ctx, cs, crcs, "default", "")
	if err != nil {
		t.Fatal(err)
	}

	const deviceID = "robot-node-1234"
	opts := repository.PublishOptions{RobotName: "my-cluster"}
	// Publish twice to cover both creating and updating the ConfigMap.
	for _, key := range []string{"testkey", "testkey2"} {
		if err := kcl.PublishKey(ctx, deviceID, key, opts); err != nil {
			t.Fatal(err)
		}

		cm, err := cs.CoreV1().ConfigMaps("default").Get(ctx, deviceID, metav1.GetOptions{})
		if err != nil {
			t.Fatal(err)
		}
		if len(cm.OwnerReferences) != 1 || cm.OwnerReferences[0].Name != "my-cluster" || cm.OwnerReferences[0].UID != "my-cluster-uid" {
			t.Errorf("after publishing %q: ConfigMap OwnerReferences = %+v, want Name=my-cluster UID=my-cluster-uid", key, cm.OwnerReferences)
		}
		if got := cm.Labels[robotNameLabel]; got != "my-cluster" {
			t.Errorf("after publishing %q: ConfigMap label %s = %q, want %q", key, robotNameLabel, got, "my-cluster")
		}
		if got := cm.Data[pubKey]; got != key {
			t.Errorf("ConfigMap key = %q, want %q", got, key)
		}
	}
}

func TestRobotCRCreatedAfterPublishKeyWithRobotNameSetsOwnerReference(t *testing.T) {
	ctx := t.Context()
	cs := fake.NewSimpleClientset()
	crcs := crfake.NewSimpleClientset()
	kcl, err := NewK8sRepository(ctx, cs, crcs, "default", "")
	if err != nil {
		t.Fatal(err)
	}

	const deviceID = "robot-node-5678"
	if err := kcl.PublishKey(ctx, deviceID, "testkey", repository.PublishOptions{RobotName: "later-cluster"}); err != nil {
		t.Fatal(err)
	}

	// The Robot CR matching the device ID is created first, but must not become
	// the owner, as the key names its owner explicitly.
	for _, robot := range []*registryv1alpha1.Robot{
		{
			ObjectMeta: metav1.ObjectMeta{
				Name:      "node-5678",
				Namespace: "default",
				UID:       types.UID("node-5678-uid"),
			},
		},
		{
			ObjectMeta: metav1.ObjectMeta{
				Name:      "later-cluster",
				Namespace: "default",
				UID:       types.UID("later-cluster-uid"),
			},
		},
	} {
		if _, err := crcs.RegistryV1alpha1().Robots("default").Create(ctx, robot, metav1.CreateOptions{}); err != nil {
			t.Fatal(err)
		}
	}

	var ownerRefs []metav1.OwnerReference
	err = wait.PollUntilContextTimeout(ctx, time.Millisecond, 5*time.Second, true, func(ctx context.Context) (bool, error) {
		cm, err := cs.CoreV1().ConfigMaps("default").Get(ctx, deviceID, metav1.GetOptions{})
		if err != nil {
			return false, err
		}
		ownerRefs = cm.OwnerReferences
		return len(ownerRefs) > 0, nil
	})
	if err != nil {
		t.Fatalf("expected ConfigMap %q to receive OwnerReference after Robot CR creation: %v", deviceID, err)
	}
	if len(ownerRefs) != 1 || ownerRefs[0].UID != "later-cluster-uid" {
		t.Errorf("ConfigMap OwnerReferences = %+v, want UID=later-cluster-uid", ownerRefs)
	}
}

func TestMigrateConfigMapsFromLegacyNamespace(t *testing.T) {
	ctx := t.Context()
	legacyRobotCM := &corev1.ConfigMap{
		ObjectMeta: metav1.ObjectMeta{
			Name:      "robot-migrated",
			Namespace: "app-token-vendor",
			Labels: map[string]string{
				managedByLabel: managedByValue,
			},
			Annotations: map[string]string{
				serviceAccountAnnotation: "svc@example.com",
			},
		},
		Data: map[string]string{pubKey: "migrated-key"},
	}
	staleLegacyCM := &corev1.ConfigMap{
		ObjectMeta: metav1.ObjectMeta{
			Name:      "robot-existing",
			Namespace: "app-token-vendor",
			Labels: map[string]string{
				managedByLabel: managedByValue,
			},
		},
		Data: map[string]string{pubKey: "old-backup-key"},
	}
	existingDefaultCM := &corev1.ConfigMap{
		ObjectMeta: metav1.ObjectMeta{
			Name:      "robot-existing",
			Namespace: "default",
			Labels: map[string]string{
				managedByLabel: managedByValue,
			},
		},
		Data: map[string]string{pubKey: "current-newer-key"},
	}
	unrelatedCM := &corev1.ConfigMap{
		ObjectMeta: metav1.ObjectMeta{
			Name:      "kube-root-ca.crt",
			Namespace: "app-token-vendor",
		},
		Data: map[string]string{"ca.crt": "cert-data"},
	}
	cs := fake.NewSimpleClientset(legacyRobotCM, staleLegacyCM, existingDefaultCM, unrelatedCM)
	robot := &registryv1alpha1.Robot{
		ObjectMeta: metav1.ObjectMeta{
			Name:      "migrated",
			Namespace: "default",
			UID:       types.UID("robot-migrated-uid"),
		},
	}
	crcs := crfake.NewSimpleClientset(robot)

	kcl, err := NewK8sRepository(ctx, cs, crcs, "default", "app-token-vendor")
	if err != nil {
		t.Fatal(err)
	}

	// Verify the ConfigMap was migrated to "default" and can be looked up
	key, err := kcl.LookupKey(ctx, "robot-migrated")
	if err != nil {
		t.Fatalf("LookupKey for migrated configmap failed: %v", err)
	}
	if key.PublicKey != "migrated-key" || key.SAName != "svc@example.com" {
		t.Fatalf("LookupKey = %+v, want PublicKey=migrated-key SAName=svc@example.com", key)
	}

	// Verify OwnerReference was added during migration
	migratedCM, err := cs.CoreV1().ConfigMaps("default").Get(ctx, "robot-migrated", metav1.GetOptions{})
	if err != nil {
		t.Fatal(err)
	}
	if len(migratedCM.OwnerReferences) != 1 || migratedCM.OwnerReferences[0].UID != "robot-migrated-uid" {
		t.Fatalf("migrated ConfigMap OwnerReferences = %+v, want UID=robot-migrated-uid", migratedCM.OwnerReferences)
	}

	// Verify the old ConfigMap was deleted from "app-token-vendor"
	if _, err := cs.CoreV1().ConfigMaps("app-token-vendor").Get(ctx, "robot-migrated", metav1.GetOptions{}); !kerrors.IsNotFound(err) {
		t.Fatalf("expected legacy ConfigMap to be deleted from app-token-vendor, got err: %v", err)
	}

	// Verify pre-existing ConfigMap in "default" was NOT overwritten by the stale backup in "app-token-vendor",
	// and that the stale copy in "app-token-vendor" was deleted.
	existingKey, err := kcl.LookupKey(ctx, "robot-existing")
	if err != nil {
		t.Fatalf("LookupKey for robot-existing failed: %v", err)
	}
	if existingKey.PublicKey != "current-newer-key" {
		t.Fatalf("existing ConfigMap in default was overwritten: got %q, want %q", existingKey.PublicKey, "current-newer-key")
	}
	if _, err := cs.CoreV1().ConfigMaps("app-token-vendor").Get(ctx, "robot-existing", metav1.GetOptions{}); !kerrors.IsNotFound(err) {
		t.Fatalf("expected stale ConfigMap robot-existing to be deleted from app-token-vendor, got err: %v", err)
	}

	// Verify unrelated ConfigMap in "app-token-vendor" was not touched
	if _, err := cs.CoreV1().ConfigMaps("app-token-vendor").Get(ctx, "kube-root-ca.crt", metav1.GetOptions{}); err != nil {
		t.Fatalf("expected unrelated ConfigMap kube-root-ca.crt to remain in app-token-vendor: %v", err)
	}
}

func TestPublishKeyWithServiceAccountOptions(t *testing.T) {
	ctx := t.Context()
	cs := fake.NewSimpleClientset()
	kcl, err := NewK8sRepository(ctx, cs, crfake.NewSimpleClientset(), "default", "")
	if err != nil {
		t.Fatal(err)
	}
	const id = "robot-testdevice"
	if err := kcl.PublishKey(ctx, id, "key1", repository.PublishOptions{
		KeyOptions: &repository.KeyOptions{
			ServiceAccount:         "svc@example.com",
			ServiceAccountDelegate: "del@example.com",
		},
	}); err != nil {
		t.Fatal(err)
	}

	k, err := kcl.LookupKey(ctx, id)
	if err != nil {
		t.Fatal(err)
	}
	if k.PublicKey != "key1" || k.SAName != "svc@example.com" || k.SADelegateName != "del@example.com" {
		t.Fatalf("LookupKey() = %+v, want PublicKey=key1 SAName=svc@example.com SADelegateName=del@example.com", k)
	}

	// Add an unrelated annotation and data key to verify in-place updates preserve them.
	cm, err := cs.CoreV1().ConfigMaps("default").Get(ctx, id, metav1.GetOptions{})
	if err != nil {
		t.Fatal(err)
	}
	cm.Annotations["example.com/custom"] = "keep-me"
	cm.Data["extra"] = "extra-val"
	if _, err := cs.CoreV1().ConfigMaps("default").Update(ctx, cm, metav1.UpdateOptions{}); err != nil {
		t.Fatal(err)
	}

	// Re-publishing with nil KeyOptions preserves existing SA annotations and unrelated fields.
	if err := kcl.PublishKey(ctx, id, "key2", repository.PublishOptions{}); err != nil {
		t.Fatal(err)
	}
	k, err = kcl.LookupKey(ctx, id)
	if err != nil {
		t.Fatal(err)
	}
	if k.PublicKey != "key2" || k.SAName != "svc@example.com" || k.SADelegateName != "del@example.com" {
		t.Fatalf("after nil-opts update: LookupKey() = %+v, want PublicKey=key2 SAName=svc@example.com SADelegateName=del@example.com", k)
	}
	cm, err = cs.CoreV1().ConfigMaps("default").Get(ctx, id, metav1.GetOptions{})
	if err != nil {
		t.Fatal(err)
	}
	if cm.Annotations["example.com/custom"] != "keep-me" || cm.Data["extra"] != "extra-val" {
		t.Fatalf("unrelated fields were not preserved: annotations=%v data=%v", cm.Annotations, cm.Data)
	}

	// Re-publishing with KeyOptions replaces SA annotations (mirroring ConfigureKey).
	if err := kcl.PublishKey(ctx, id, "key3", repository.PublishOptions{
		KeyOptions: &repository.KeyOptions{
			ServiceAccount:         "svc@example.com",
			ServiceAccountDelegate: "del2@example.com",
		},
	}); err != nil {
		t.Fatal(err)
	}
	k, err = kcl.LookupKey(ctx, id)
	if err != nil {
		t.Fatal(err)
	}
	if k.PublicKey != "key3" || k.SAName != "svc@example.com" || k.SADelegateName != "del2@example.com" {
		t.Fatalf("after delegate update: LookupKey() = %+v, want PublicKey=key3 SAName=svc@example.com SADelegateName=del2@example.com", k)
	}

	// Passing KeyOptions with empty ServiceAccountDelegate clears it while keeping ServiceAccount and unrelated annotations.
	if err := kcl.PublishKey(ctx, id, "key4", repository.PublishOptions{
		KeyOptions: &repository.KeyOptions{
			ServiceAccount: "svc@example.com",
		},
	}); err != nil {
		t.Fatal(err)
	}
	k, err = kcl.LookupKey(ctx, id)
	if err != nil {
		t.Fatal(err)
	}
	if k.PublicKey != "key4" || k.SAName != "svc@example.com" || k.SADelegateName != "" {
		t.Fatalf("after delegate clear: LookupKey() = %+v, want PublicKey=key4 SAName=svc@example.com SADelegateName=\"\"", k)
	}
	cm, err = cs.CoreV1().ConfigMaps("default").Get(ctx, id, metav1.GetOptions{})
	if err != nil {
		t.Fatal(err)
	}
	if _, exists := cm.Annotations[serviceAccountDelegateAnnotation]; exists {
		t.Fatalf("expected %q annotation to be deleted, got %v", serviceAccountDelegateAnnotation, cm.Annotations)
	}
	if cm.Annotations["example.com/custom"] != "keep-me" {
		t.Fatalf("unrelated annotation was not preserved: %v", cm.Annotations)
	}

	// Passing empty KeyOptions clears both SA annotations.
	if err := kcl.PublishKey(ctx, id, "key5", repository.PublishOptions{
		KeyOptions: &repository.KeyOptions{},
	}); err != nil {
		t.Fatal(err)
	}
	k, err = kcl.LookupKey(ctx, id)
	if err != nil {
		t.Fatal(err)
	}
	if k.PublicKey != "key5" || k.SAName != "" || k.SADelegateName != "" {
		t.Fatalf("after clearing all options: LookupKey() = %+v, want empty SAName and SADelegateName", k)
	}
}

func TestPublishKeyUpdatePreservesAndSwitchesRobotName(t *testing.T) {
	ctx := t.Context()
	cs := fake.NewSimpleClientset()
	crcs := crfake.NewSimpleClientset(
		&registryv1alpha1.Robot{
			ObjectMeta: metav1.ObjectMeta{
				Name:      "cluster-a",
				Namespace: "default",
				UID:       types.UID("cluster-a-uid"),
			},
		},
		&registryv1alpha1.Robot{
			ObjectMeta: metav1.ObjectMeta{
				Name:      "cluster-b",
				Namespace: "default",
				UID:       types.UID("cluster-b-uid"),
			},
		},
	)
	kcl, err := NewK8sRepository(ctx, cs, crcs, "default", "")
	if err != nil {
		t.Fatal(err)
	}

	const deviceID = "robot-node-9999"
	if err := kcl.PublishKey(ctx, deviceID, "key1", repository.PublishOptions{RobotName: "cluster-a"}); err != nil {
		t.Fatal(err)
	}

	// Re-publishing without RobotName preserves the existing robot-name label and owner reference.
	if err := kcl.PublishKey(ctx, deviceID, "key2", repository.PublishOptions{}); err != nil {
		t.Fatal(err)
	}
	cm, err := cs.CoreV1().ConfigMaps("default").Get(ctx, deviceID, metav1.GetOptions{})
	if err != nil {
		t.Fatal(err)
	}
	if got := cm.Labels[robotNameLabel]; got != "cluster-a" {
		t.Errorf("robot-name label = %q, want %q", got, "cluster-a")
	}
	if len(cm.OwnerReferences) != 1 || cm.OwnerReferences[0].UID != "cluster-a-uid" {
		t.Errorf("OwnerReferences = %+v, want UID=cluster-a-uid", cm.OwnerReferences)
	}

	// Re-publishing with a new RobotName switches both label and owner reference.
	if err := kcl.PublishKey(ctx, deviceID, "key3", repository.PublishOptions{RobotName: "cluster-b"}); err != nil {
		t.Fatal(err)
	}
	cm, err = cs.CoreV1().ConfigMaps("default").Get(ctx, deviceID, metav1.GetOptions{})
	if err != nil {
		t.Fatal(err)
	}
	if got := cm.Labels[robotNameLabel]; got != "cluster-b" {
		t.Errorf("robot-name label = %q, want %q", got, "cluster-b")
	}
	if len(cm.OwnerReferences) != 1 || cm.OwnerReferences[0].UID != "cluster-b-uid" {
		t.Errorf("OwnerReferences = %+v, want UID=cluster-b-uid", cm.OwnerReferences)
	}

	// Re-publishing with a new RobotName that does not exist yet updates the
	// label and clears the stale owner reference.
	if err := kcl.PublishKey(ctx, deviceID, "key4", repository.PublishOptions{RobotName: "cluster-pending"}); err != nil {
		t.Fatal(err)
	}
	cm, err = cs.CoreV1().ConfigMaps("default").Get(ctx, deviceID, metav1.GetOptions{})
	if err != nil {
		t.Fatal(err)
	}
	if got := cm.Labels[robotNameLabel]; got != "cluster-pending" {
		t.Errorf("robot-name label = %q, want %q", got, "cluster-pending")
	}
	if len(cm.OwnerReferences) != 0 {
		t.Errorf("OwnerReferences = %+v, want empty", cm.OwnerReferences)
	}
}

func TestPublishAndConfigureRejectUnmanagedConfigMap(t *testing.T) {
	ctx := t.Context()
	unmanaged := &corev1.ConfigMap{
		ObjectMeta: metav1.ObjectMeta{
			Name:        "kube-root-ca.crt",
			Namespace:   "default",
			Annotations: map[string]string{"example.com/keep": "yes"},
		},
		Data: map[string]string{"ca.crt": "cert-data"},
	}
	otherManaged := &corev1.ConfigMap{
		ObjectMeta: metav1.ObjectMeta{
			Name:      "other-app-config",
			Namespace: "default",
			Labels:    map[string]string{managedByLabel: "other-controller"},
		},
		Data: map[string]string{"cfg": "value"},
	}
	cs := fake.NewSimpleClientset(unmanaged, otherManaged)
	robot := &registryv1alpha1.Robot{
		ObjectMeta: metav1.ObjectMeta{
			Name:      "some-robot",
			Namespace: "default",
			UID:       types.UID("some-robot-uid"),
		},
	}
	crcs := crfake.NewSimpleClientset(robot)
	kcl, err := NewK8sRepository(ctx, cs, crcs, "default", "")
	if err != nil {
		t.Fatal(err)
	}

	for _, name := range []string{"kube-root-ca.crt", "other-app-config"} {
		t.Run("publish_"+name, func(t *testing.T) {
			err := kcl.PublishKey(ctx, name, "injected-key", repository.PublishOptions{
				RobotName: "some-robot",
				KeyOptions: &repository.KeyOptions{
					ServiceAccount:         "svc@example.com",
					ServiceAccountDelegate: "del@example.com",
				},
			})
			if !errors.Is(err, repository.ErrConflict) {
				t.Fatalf("PublishKey(%q) error = %v, want repository.ErrConflict", name, err)
			}
			cm, err := cs.CoreV1().ConfigMaps("default").Get(ctx, name, metav1.GetOptions{})
			if err != nil {
				t.Fatal(err)
			}
			if _, ok := cm.Data[pubKey]; ok {
				t.Errorf("unmanaged ConfigMap %q was modified with pubKey", name)
			}
			if cm.Labels[managedByLabel] == managedByValue {
				t.Errorf("unmanaged ConfigMap %q was stamped with managed-by=%s", name, managedByValue)
			}
			if len(cm.OwnerReferences) != 0 {
				t.Errorf("unmanaged ConfigMap %q received OwnerReferences: %+v", name, cm.OwnerReferences)
			}
			if cm.Annotations[serviceAccountAnnotation] != "" || cm.Annotations[serviceAccountDelegateAnnotation] != "" {
				t.Errorf("unmanaged ConfigMap %q received SA annotations: %v", name, cm.Annotations)
			}
		})

		t.Run("configure_"+name, func(t *testing.T) {
			err := kcl.ConfigureKey(ctx, name, repository.KeyOptions{
				ServiceAccount:         "svc@example.com",
				ServiceAccountDelegate: "del@example.com",
			})
			if !errors.Is(err, repository.ErrNotFound) {
				t.Fatalf("ConfigureKey(%q) error = %v, want repository.ErrNotFound", name, err)
			}
			cm, err := cs.CoreV1().ConfigMaps("default").Get(ctx, name, metav1.GetOptions{})
			if err != nil {
				t.Fatal(err)
			}
			if cm.Annotations[serviceAccountAnnotation] != "" || cm.Annotations[serviceAccountDelegateAnnotation] != "" {
				t.Errorf("unmanaged ConfigMap %q was mutated by ConfigureKey: %v", name, cm.Annotations)
			}
			if _, err := kcl.LookupKey(ctx, name); !errors.Is(err, repository.ErrNotFound) {
				t.Errorf("LookupKey(%q) error = %v, want ErrNotFound (informer store should not be polluted)", name, err)
			}
		})
	}

	cm, err := cs.CoreV1().ConfigMaps("default").Get(ctx, "kube-root-ca.crt", metav1.GetOptions{})
	if err != nil {
		t.Fatal(err)
	}
	if cm.Data["ca.crt"] != "cert-data" || cm.Annotations["example.com/keep"] != "yes" {
		t.Errorf("kube-root-ca.crt original contents changed: data=%v annotations=%v", cm.Data, cm.Annotations)
	}
}

func TestPublishKeyUpdateRefreshesOwnerReferenceWithoutRobotName(t *testing.T) {
	ctx := t.Context()
	// Start with an existing managed ConfigMap whose OwnerReference has a stale UID,
	// and a Robot CR with a new UID.
	staleCM := &corev1.ConfigMap{
		ObjectMeta: metav1.ObjectMeta{
			Name:      "robot-foo",
			Namespace: "default",
			Labels:    map[string]string{managedByLabel: managedByValue},
			OwnerReferences: []metav1.OwnerReference{
				{
					APIVersion: registryv1alpha1.SchemeGroupVersion.String(),
					Kind:       "Robot",
					Name:       "foo",
					UID:        types.UID("old-foo-uid"),
				},
			},
		},
		Data: map[string]string{pubKey: "key1"},
	}
	fooRobot := &registryv1alpha1.Robot{
		ObjectMeta: metav1.ObjectMeta{
			Name:      "foo",
			Namespace: "default",
			UID:       types.UID("new-foo-uid"),
		},
	}
	clusterRobot := &registryv1alpha1.Robot{
		ObjectMeta: metav1.ObjectMeta{
			Name:      "my-cluster",
			Namespace: "default",
			UID:       types.UID("my-cluster-uid"),
		},
	}
	cs := fake.NewSimpleClientset(staleCM)
	crcs := crfake.NewSimpleClientset(fooRobot, clusterRobot)
	kcl, err := NewK8sRepository(ctx, cs, crcs, "default", "")
	if err != nil {
		t.Fatal(err)
	}

	// Re-publishing robot-foo without RobotName refreshes its stale OwnerReference.
	if err := kcl.PublishKey(ctx, "robot-foo", "key2", repository.PublishOptions{}); err != nil {
		t.Fatal(err)
	}
	cm, err := cs.CoreV1().ConfigMaps("default").Get(ctx, "robot-foo", metav1.GetOptions{})
	if err != nil {
		t.Fatal(err)
	}
	if len(cm.OwnerReferences) != 1 || cm.OwnerReferences[0].UID != "new-foo-uid" {
		t.Fatalf("robot-foo OwnerReferences = %+v, want UID=new-foo-uid", cm.OwnerReferences)
	}

	// Re-publishing a device with an explicit robot-name label without passing
	// RobotName preserves the label and owner without issuing a live Robots.Get
	// for the derived device ID name.
	if err := kcl.PublishKey(ctx, "robot-node-4242", "key1", repository.PublishOptions{RobotName: "my-cluster"}); err != nil {
		t.Fatal(err)
	}
	crcs.ClearActions()
	if err := kcl.PublishKey(ctx, "robot-node-4242", "key2", repository.PublishOptions{}); err != nil {
		t.Fatal(err)
	}
	if actions := crcs.Actions(); len(actions) != 0 {
		t.Errorf("unexpected live Robot API actions during cached update: %+v", actions)
	}
	cm, err = cs.CoreV1().ConfigMaps("default").Get(ctx, "robot-node-4242", metav1.GetOptions{})
	if err != nil {
		t.Fatal(err)
	}
	if cm.Labels[robotNameLabel] != "my-cluster" || len(cm.OwnerReferences) != 1 || cm.OwnerReferences[0].UID != "my-cluster-uid" {
		t.Errorf("robot-node-4242 label=%q OwnerReferences=%+v, want my-cluster / my-cluster-uid", cm.Labels[robotNameLabel], cm.OwnerReferences)
	}
}
